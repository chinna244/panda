"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The race slot driver (board/drivers/race.h) on the Mazda slot, through libpanda: a radar sends
CRZ_INFO every 20 ms, the PCM sends 0xFD and the burst behind it every 20 ms and reads CRZ_INFO
1 ms after 0xFD is due, and this test plays the bus in between: the lowest ID pending goes next,
so the burst beats the panda's hold frames, and those beat the radar.
"""
import ctypes
import math
import os
import random
import re
import unittest

import opendbc
from opendbc.car.mazda.mazdacan import crz_info_checksum
from opendbc.car.mazda.values import MazdaSafetyFlags
from opendbc.car.structs import CarParams
from panda.tests.libpanda import libpanda_py

lib = libpanda_py.libpanda
CANPacket = libpanda_py.CANPacket

RADAR_RACE, RACE_PROBE = (f.value for f in (MazdaSafetyFlags.RADAR_RACE, MazdaSafetyFlags.RACE_PROBE))  # the race always holds
CRZ_INFO, CRZ_CTRL, CRZ_EVENTS, ENGINE = 0x21B, 0x21C, 0x21F, 0xFD
HOLD_ID = 0x21A << 18
PERIOD = 20000
RADAR_US = 236   # CRZ_INFO on the bus
OURS_US = 230
OURS_LATENCY_US = 200  # from the radar's frame ending to ours being queued (433 us end to end on the car)
BEACON_US = 230
HOLD_US = 292
HOLD_BUFS = 0b11110  # the hold's dedicated buffers; the controller sends the lowest pending first


def hold_buf(pending):
  return (pending & -pending).bit_length() - 1

RADAR = 1_000_000  # the radar's first frame
BURST_US = 1900  # 0xFD and the PCM frames queued behind it
READ_US = 1000   # the PCM reads this long after 0xFD is due (q = 19),
READ_Q4_US = -3930  # or 4, 9 or 14 ms before it, set when the PCM powers up (q = 4 here)
ECHO_LAG = 3     # cycles from a read to the CRZ_EVENTS that reports it
DSC_BRAKE = 0x21E  # the DSC's answer to the PCM's brake request: like CRZ_EVENTS, above the hold's ID
KEEP_US = 230      # CRZ_EVENTS or 0x21E on the bus

for name, argtypes, restype in (
  ("race_cal_seed", [ctypes.c_uint32, ctypes.c_uint8, ctypes.c_uint32], None),
  ("can_send", [ctypes.POINTER(CANPacket), ctypes.c_uint8, ctypes.c_bool], None),
  ("race_test_rx", [ctypes.POINTER(CANPacket), ctypes.c_uint8], None),
  ("shadow_test_rx", [ctypes.POINTER(CANPacket), ctypes.c_uint8], None),
  ("race_test_tx_done", [ctypes.c_uint8, ctypes.c_uint32], None),
  ("race_hw_cancel", [ctypes.c_uint8, ctypes.c_uint8], None),   # a frame leaves the bus, and
  ("race_tx_done", [ctypes.c_uint8, ctypes.c_uint32], None),     # the panda hears of it: two steps when its interrupt is late
  ("race_test_set_state", [ctypes.c_bool, ctypes.c_bool], None),
  ("race_test_reset", [], None),
  ("race_timer_hold", [], None),
  ("race_probe_set", [ctypes.c_uint32, ctypes.c_uint8], None),
  ("race_probe_skip", [ctypes.c_uint32], None),
):
  getattr(lib, name).argtypes = argtypes
  getattr(lib, name).restype = restype


class HwFrame(ctypes.Structure):
  _fields_ = [("bus", ctypes.c_uint8), ("buf", ctypes.c_uint8), ("pad", ctypes.c_uint8 * 2), ("addr", ctypes.c_uint32),
              ("extended", ctypes.c_uint8), ("len", ctypes.c_uint8), ("data", ctypes.c_uint8 * 8)]


class Telemetry(ctypes.LittleEndianStructure):
  _pack_ = 1
  _fields_ = [(n, ctypes.c_uint32) for n in ("seq", "fires", "holds", "hold_hits", "hold_misses", "sender_start",
                                               "sender_end", "ours_end", "beacon_start", "sender_next", "beacon_next",
                                               "sender_per_q8", "beacon_per_q8", "gap_us", "hold_frames", "hold_done",
                                               "bus_errors", "hold_t0", "hold_last")] + \
             [(n, ctypes.c_uint8) for n in ("hold_due", "hold_paused", "probe", "read")] + \
             [("read_moves", ctypes.c_uint32), ("read_phase", ctypes.c_uint32)] + \
             [(n, ctypes.c_uint8) for n in ("cal_state", "cal_source", "cal_why", "cal_tries")] + \
             [("cal_lo", ctypes.c_uint32), ("cal_width", ctypes.c_uint32), ("cal_steps", ctypes.c_uint16),
              ("cal_lag", ctypes.c_uint8), ("cal_seen", ctypes.c_uint8), ("cal_renew", ctypes.c_uint8),
              ("cal_runs", ctypes.c_uint8), ("read_over", ctypes.c_uint16), ("echo_frames", ctypes.c_uint32),
              ("echo_stale", ctypes.c_uint32)] + \
             [(n, ctypes.c_uint16) for n in ("hold_slips", "sender_early", "sender_jitter", "gap_max", "hold_cut",
                                                     "hold_lead", "hold_span_max", "hold_far", "guard_skips", "guard_kept",
                                                     "guard_late", "guard_gap_max", "keep_waits", "keep_late", "keep_caught",
                                                     "keep_yields")] + \
             [("gap_free", ctypes.c_uint32), ("gap_1ms", ctypes.c_uint16), ("gap_2ms", ctypes.c_uint16), ("gap_over", ctypes.c_uint16),
              ("cal_answer", ctypes.c_uint8), ("cal_pending", ctypes.c_uint8),
              ("shadow_sent", ctypes.c_uint32), ("shadow_us", ctypes.c_uint32), ("shadow_1ms", ctypes.c_uint16),
              ("shadow_2ms", ctypes.c_uint16), ("shadow_max", ctypes.c_uint16), ("shadow_lost", ctypes.c_uint16)]


timer = ctypes.c_uint32.in_dll(lib, "timer")
hw_log = (HwFrame * 64).in_dll(lib, "race_hw_log")
hw_log_n = ctypes.c_uint32.in_dll(lib, "race_hw_log_n")
hw_pending = ctypes.c_uint32.in_dll(lib, "race_hw_pending_mask")
timer_at = (ctypes.c_uint32 * 2).in_dll(lib, "race_hw_timer_at")
timer_armed = (ctypes.c_uint32 * 2).in_dll(lib, "race_hw_timer_armed")
hw_errors = ctypes.c_uint32.in_dll(lib, "race_hw_error_cnt")
tel = Telemetry.in_dll(lib, "race_telemetry")


def crz_info(ctr, accel_raw=4095, active=True):
  d = bytearray(8)
  f1 = 4095
  d[0] = (f1 >> 11) & 0x03
  d[1] = (f1 >> 3) & 0xFF
  d[2] = ((f1 << 5) & 0xE0) | ((accel_raw >> 11) & 0x03)
  d[3] = (accel_raw >> 3) & 0xFF
  d[4] = ((accel_raw << 5) & 0xE0) | (0x02 if active else 0)
  d[6] = ctr & 0x0F
  d[7] = crz_info_checksum(d)
  return bytes(d)


EPS_FB = 0x6B2   # the angle EPS's feedback: the lowest ID on the bus
EPS_PER = 12000
EPS_US = 250
BG_US = 250      # other senders' frames between the radar's ID and 0x6B2's: the hold keeps them back too
STEER_GATE_US = 48000  # the panda refuses a steering frame once the last 0x6B2 is this old (opendbc mazda_angle.h)


class Feedback:
  """The angle EPS's 0x6B2 every per us from one mailbox, its 0x6B3 behind it: they go only when nothing else is
  pending, and the EPS drops a new pair while the last 0x6B2 still waits (cave tx_send, its counter handed back).
  Other senders' frames, all ahead of 0x6B2 and behind the hold: one every bg_per us, and burst_n at once every
  100 ms (the car's 100 ms traffic). heard: the panda receives the 0x6B2s (off: as before the guard, or an EPS that
  stopped sending, as far as the panda can tell; the bus the same)."""

  def __init__(self, phase, bg_per, burst_n=0, per=EPS_PER + 2.5, heard=True):
    self.next, self.per, self.heard = float(phase), per, heard
    self.bg_next, self.bg_per = float(phase), bg_per
    self.burst_next, self.burst_n = float(phase) + 37000, burst_n
    self.pending = False
    self.slow = False  # its 0x6B3
    self.backlog = 0
    self.refused = 0
    self.arrivals = []

  def due(self, t):
    while self.next <= t:
      if self.pending:
        self.refused += 1
      self.pending = True
      self.next += self.per
    while self.bg_per and self.bg_next <= t:
      self.backlog += 1
      self.bg_next += self.bg_per
    while self.burst_n and self.burst_next <= t:
      self.backlog += self.burst_n
      self.burst_next += 100000

  def upcoming(self):
    return math.ceil(min(x for x, on in ((self.next, True), (self.bg_next, self.bg_per), (self.burst_next, self.burst_n)) if on))

  def max_gap(self, after=0):
    a = [x for x in self.arrivals if x >= after]
    return max(b - a for a, b in zip(a, a[1:], strict=False))


class Bus:
  """Just enough bus. Each cycle the radar's frame is due at its time and 0xFD at its own; the
  PCM's burst follows 0xFD; a hold frame goes whenever one is pending and 0xFD is not; the radar
  goes when nothing else is pending; ours follows the radar unless the burst is pending. train_us
  of other senders' frames, all with IDs below CRZ_INFO, are due as the radar's frame is: they beat
  the hold frames and ours, and the radar's frame only gets in first unheld. stale counts the PCM's
  reads that found the radar's frame newer than ours. fb: the angle EPS's feedback and the traffic ahead of it (Feedback),
  sent whenever the bus is otherwise free."""

  def __init__(self, test, radar_phase, beacon_phase, radar_per=PERIOD, beacon_per=PERIOD, beacon_late=lambda n: 0, train_us=0,
               read_us=READ_US, radar_late=lambda n: 0, irq_late=lambda n: 0, fb=None, keep_us=None, dsc_us=None, keep_jitter=0,
               keep_late=None, dsc_late=None, read_late=lambda n: 0, takes_repeats=False):
    self.fb = fb
    # keep_us: the PCM's CRZ_EVENTS goes on the bus, due this long after 0xFD's tick (its next 5 ms transmit tick), and
    # carries the echo; dsc_us: the DSC's 0x21E is due this long after the tick. Both wait for anything with a lower
    # ID; each is up to keep_jitter late, at random. Without keep_us CRZ_EVENTS only reports the echo, off the bus.
    # keep_late, dsc_late: how late each is in cycle n instead (dsc_late None: no 0x21E in that cycle).
    self.keep_us, self.dsc_us, self.keep_jitter = keep_us, dsc_us, keep_jitter
    self.keep_rnd = random.Random(7)
    self.keep_late = keep_late or (lambda n: self.keep_rnd.randint(0, self.keep_jitter))
    self.dsc_late = dsc_late or (lambda n: self.keep_rnd.randint(0, self.keep_jitter))
    self.keep_log = []  # per cycle with keep_us: (n, frame, due, start, radar due, radar start)
    self.radar_start = None
    self.free = None              # when the last cycle left the bus
    self.radar_late = radar_late  # the bus keeps the radar's frame back this long in cycle n
    self.irq_late = irq_late      # the panda hears this late that a hold frame left the bus, in cycle n
    self.reports = []             # (when, buffer): hold frames gone that the panda has yet to hear of
    self.train_us = train_us
    self.read_us = read_us  # the PCM's read, after 0xFD's tick,
    self.read_late = read_late  # and this much later in cycle n
    self.takes_repeats = takes_repeats  # it acts on a repeated counter: the radar's frame, read, is the radar's accel
    self.ours_raw = None    # the accel in our last frame,
    self.taken = 4095       # the one the PCM has,
    self.echoes = []        # and the ones its CRZ_EVENTS has still to report
    self.beacon_late = beacon_late  # 0xFD starts this long after its timer tick; the read does not move
    self.test = test
    self.radar_phase, self.beacon_phase = radar_phase, beacon_phase
    self.radar_per, self.beacon_per = radar_per, beacon_per
    self.ctr = 0
    self.seen = 0
    self.last_raw = None
    self.stale = []        # cycles
    self.held = []         # cycles a hold ran in
    self.clock = 0
    self.hold_frames = []  # per hold
    self.stray = 0         # hold frames still pending once 0xFD was seen
    self.ours_late = []    # per cycle: from the radar's frame being due to ours ending

  def at(self, t):
    timer.value = int(t) & 0xFFFFFFFF
    self.clock = max(self.clock, int(t))

  def ours(self):
    n = 0
    while self.seen < hw_log_n.value:
      f = hw_log[self.seen % 64]
      if f.buf == 0:
        self.test.assertEqual((CRZ_INFO, 0), (f.addr, f.extended))
        self.test.assertEqual((self.ctr + 1) & 0xF, f.data[6] & 0xF)
        self.last_raw, self.ours_raw = self.ours_raw, ((f.data[2] & 0x3) << 11) | (f.data[3] << 3) | (f.data[4] >> 5)
        n += 1
      else:
        self.test.assertEqual((HOLD_ID, 1, 8), (f.addr, f.extended, f.len))
      self.seen += 1
    return n

  def rx(self, addr, dat, t):
    self.at(t)
    lib.race_test_rx(ctypes.byref(libpanda_py.make_CANPacket(addr, 0, dat)), 0)

  def idle(self, t, until):
    """The bus with nothing of the race's pending from t to until: the feedback's traffic has it. Returns when it is
    free again (past until when a frame started before it)."""
    fb = self.fb
    while fb is not None and t < until:
      fb.due(t)
      if fb.backlog:
        fb.backlog -= 1
        t += BG_US + 6
      elif fb.pending:
        fb.pending, fb.slow = False, True
        t += EPS_US
        fb.arrivals.append(t)
        if fb.heard:
          self.rx(EPS_FB, bytes(8), t)
        t += 6
      elif fb.slow:
        fb.slow = False
        t += EPS_US + 6
      else:
        t = min(fb.upcoming(), until)
    return max(t, until)

  def cycle(self, n, op_accel_raw=4095, radar_active=True):
    radar = int(n * self.radar_per + self.radar_phase) + self.radar_late(n)
    tick = int(n * self.beacon_per + self.beacon_phase)
    beacon = tick + self.beacon_late(n)
    self.at(radar - 5000)
    if op_accel_raw is not None:  # None: openpilot sends nothing
      lib.can_send(ctypes.byref(libpanda_py.make_CANPacket(CRZ_INFO, 0, crz_info(0, op_accel_raw))), 0, False)
    # the bus from the earliest event on: (time it is free, what has gone)
    t = min(radar, beacon)
    keep_due = {}  # frame: when due, until it has gone
    if self.keep_us is not None:
      keep_due[CRZ_EVENTS] = tick + self.keep_us + self.keep_late(n)
    if self.dsc_us is not None and (late := self.dsc_late(n)) is not None:
      keep_due[DSC_BRAKE] = tick + self.dsc_us + late
    keep_start = {}
    if keep_due:
      t = min(t, *keep_due.values())
    hold_at = None
    if timer_armed[1]:
      hold_at = radar + sdiff(timer_at[1], radar)
      t = min(t, hold_at)
    if self.free is not None and self.free < t:
      t = self.idle(self.free, t)
    beacon_end = radar_end = ours_end = None
    train = radar + 1 if self.train_us else None  # due just behind the radar's frame
    frames = 0
    def report(until):
      for due, buf in sorted(r for r in self.reports if r[0] <= until):
        self.reports.remove((due, buf))
        when = max(due, self.clock)  # an interrupt runs after what was handled before it
        self.at(when)
        lib.race_tx_done(buf, when)

    def fire_hold():
      """Runs the hold's timer; returns when it runs again (a hold waiting for a kept frame), or None."""
      self.at(hold_at)
      timer_armed[1] = 0
      lib.race_timer_hold()
      if not self.held or self.held[-1] != n:
        self.held.append(n)
      return radar + sdiff(timer_at[1], radar) if timer_armed[1] else None

    for _ in range(96):
      report(t)
      if hold_at is not None and t >= hold_at:
        hold_at = fire_hold()
      pending_hold = hw_pending.value & HOLD_BUFS
      if beacon_end is None and t >= beacon:
        beacon_end = t + BEACON_US  # 0xFD, then the burst behind it
        self.rx(ENGINE, bytes(8), beacon_end)
        self.stray += bin(hw_pending.value & HOLD_BUFS).count("1")
        t += BURST_US
      elif train is not None and t >= train and (radar_end is not None or hold_at is None and t > radar):
        t += self.train_us
        train = None
      elif pending_hold:
        buf = hold_buf(pending_hold)
        t += HOLD_US + 6
        late = self.irq_late(n)
        if late:
          report(t)  # what the panda hears of while this frame is on the bus finds it still pending
          lib.race_hw_cancel(0, buf)
          self.reports.append((t + late, buf))
        else:
          self.at(t)
          lib.race_test_tx_done(buf, t)
        frames += 1
      elif radar_end is None and t >= radar:
        radar_end = t + RADAR_US
        self.radar_start = t
        if hold_at is not None and hold_at < radar_end:
          fire_hold()  # with the radar's frame already on the bus: too late for it
        self.ctr = (self.ctr + 1) & 0xF
        self.rx(CRZ_INFO, crz_info(self.ctr, active=radar_active), radar_end)
        hold_at = None  # a timer still to run is the next cycle's from here: the panda set it again at this frame
        self.sent = self.ours()
        t = radar_end + 6
      elif radar_end is not None and ours_end is None and self.sent and t >= radar_end + OURS_LATENCY_US:
        ours_end = t + OURS_US
        self.at(ours_end)
        lib.race_test_tx_done(0, ours_end)
        self.ours_late.append(ours_end - radar)
        t = ours_end + 6
      elif any(t >= due for due in keep_due.values()):
        addr = min(a for a, due in keep_due.items() if t >= due)  # 0x21E beats CRZ_EVENTS
        keep_start[addr] = t
        t += KEEP_US
        dat = bytearray(8)
        if addr == CRZ_EVENTS:
          echo = self.echoes.pop(0) if len(self.echoes) >= ECHO_LAG else self.taken
          dat[3] = max(0, min(255, round(echo / 1024 * 31.75)))
        self.rx(addr, bytes(dat), t)
        self.keep_log.append((n, addr, keep_due.pop(addr), keep_start[addr], radar, None))
        t += 6
      elif radar_end is not None and beacon_end is not None and (ours_end is not None or not self.sent) and not keep_due:
        self.free = t
        break
      else:
        t = self.idle(t, min(x for x in (radar if radar_end is None else None, beacon if beacon_end is None else None, hold_at, train,
                            radar_end + OURS_LATENCY_US if radar_end is not None and ours_end is None and self.sent else None,
                            *keep_due.values(), *(r[0] for r in self.reports))
                if x is not None and x > t))
    else:
      self.test.fail(f"cycle {n} never ended")
    if frames:
      self.hold_frames.append(frames)
    read = tick + self.read_us
    read += PERIOD * round((radar - read) / PERIOD)  # the read nearest this cycle's frames
    read += self.read_late(n)
    if self.sent and radar_end <= read < ours_end:
      self.stale.append(n)  # the radar's frame, a repeat: the PCM keeps what it has, or takes it
      if self.takes_repeats:
        self.taken = 4095
    elif self.sent:
      self.taken = self.ours_raw if ours_end <= read else (self.last_raw if self.last_raw is not None else self.taken)
    # CRZ_EVENTS byte 3: the accel the PCM has, 1/31.75 m/s2 from -4
    self.echoes.append(self.taken)
    for i in range(max(0, len(self.keep_log) - 2), len(self.keep_log)):
      c, a, due, st, rd, _ = self.keep_log[i]
      if c == n:
        self.keep_log[i] = (c, a, due, st, rd, self.radar_start)
    if self.keep_us is None and len(self.echoes) > ECHO_LAG:
      dat = bytearray(8)
      dat[3] = max(0, min(255, round(self.echoes.pop(0) / 1024 * 31.75)))
      self.rx(CRZ_EVENTS, bytes(dat), max(t, read) + 50)
    return self.sent


def ramp(n):
  """openpilot's accel moving by 0.4 m/s2 a second between -0.5 and +0.5: a frame not taken shows in the echo."""
  return 4095 + abs((n * 8) % 2048 - 1024) - 512


def sdiff(a, b):
  """a - b on the panda's 32-bit microsecond clock."""
  return ((a - b + 0x80000000) & 0xFFFFFFFF) - 0x80000000


def pushed_behind(bus, addr):
  """Cycles where the kept frame addr was due ahead of the radar's frame and went out behind it."""
  return [n for n, a, due, start, radar_due, radar_start in bus.keep_log
          if a == addr and radar_start is not None and due < radar_due - 100 and start > radar_start]


def order_flips(bus, addr):
  """Cycles where the kept frame addr, due ahead of the radar's frame, went the other way round to the cycle before:
  what the radar ends cruise over (FCW_ALARM 6). The order itself, either way, it takes."""
  order = [(n, start > radar_start) for n, a, due, start, radar_due, radar_start in bus.keep_log
           if a == addr and radar_start is not None and due < radar_due - 100]
  return [n for (m, before), (n, now) in zip(order, order[1:], strict=False) if n == m + 1 and now != before]


def configure(param, allowed=True, moving=True):
  """The Mazda mode under param, from power-up."""
  assert lib.set_safety_hooks(CarParams.SafetyModel.mazda, param) == 0
  lib.race_test_reset()
  lib.race_test_set_state(allowed, moving)


class TestRace(unittest.TestCase):
  def setUp(self):
    configure(RADAR_RACE)

  def run_bus(self, bus, cycles, start=0, **kw):
    for n in range(start, cycles):
      self.assertEqual(1, bus.cycle(n, **kw))  # our frame after every radar frame

  def test_a_denso_pcm_still_takes_ours_under_the_hold(self):
    # A Denso PCM takes any CRZ_INFO that follows the radar's before its next (up to ~12 ms); it gets the hold
    # too (opendbc mazda_race_slot). Worst phase: the radar's frame due just ahead of 0xFD, held every cycle.
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100)
    self.run_bus(bus, 200)  # ours after every radar frame, with the radar's counter + 1
    self.assertGreater(len(bus.held), 100)
    self.assertEqual(200, len(bus.ours_late))
    self.assertLess(max(bus.ours_late), 4000 + BURST_US + RADAR_US + OURS_LATENCY_US + OURS_US)
    self.assertLess(max(bus.ours_late), 12000)
    self.assertEqual(0, bus.stray)

  def test_holds_a_radar_frame_due_just_ahead_of_the_beacon(self):
    # The radar's frame is due to end 100 us before 0xFD: unheld it gets in ahead of the PCM's
    # burst, which then goes between it and ours, and the PCM reads the radar's frame. Held until
    # 0xFD is on the bus, it follows the burst, and so does ours.
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100)
    self.run_bus(bus, 700)
    first = bus.held[0]
    self.assertLess(first, 100)
    self.assertEqual(list(range(first, 700)), bus.held)  # every cycle, to the end: held frames do not move the prediction
    self.assertEqual([], [n for n in bus.stale if n >= first])
    self.assertEqual(tel.holds, tel.hold_hits)
    self.assertEqual(0, bus.stray)  # none left for after the burst
    self.assertLessEqual(max(bus.hold_frames), 10)  # longer as the prediction ages, never past the hold's 4 ms

  def test_holds_a_radar_frame_due_just_after_the_beacon(self):
    # Due 100 us after 0xFD's tick: the burst keeps the radar's frame back, unless 0xFD starts late
    # (its interrupt's latency, 250 us on every other cycle here) and the radar gets in first.
    def late(n):
      return 250 * (n % 2)
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR - 100, beacon_late=late)
    self.run_bus(bus, 400)
    self.assertGreater(tel.holds, 200)
    self.assertEqual([], [n for n in bus.stale if n >= bus.held[0]])

  def test_holds_a_radar_frame_a_train_ties_to_the_burst(self):
    # The radar's frame ends 1.7 ms before 0xFD, and other senders' frames with lower IDs fill the
    # bus from there to the burst (owner's route 000001f4, t 494-497: 0x78,
    # 0x79, 0x86, 0x211, 0x215, 0x217, 0x75, 0x76). Ours loses to every one of them and to the
    # burst, so unheld the PCM reads the radar's frame cycle after cycle.
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 1700, train_us=1700)
    self.run_bus(bus, 700)
    first = bus.held[0]
    self.assertLess(first, 100)
    self.assertEqual(list(range(first, 700)), bus.held)
    self.assertEqual([], [n for n in bus.stale if n >= first])
    self.assertEqual(tel.holds, tel.hold_hits)
    self.assertEqual(0, bus.stray)

  def test_finds_a_read_outside_the_burst_and_holds_for_it(self):
    # A PCM that reads 4 ms before 0xFD (q = 4), where no burst keeps the radar's frame back. The radar's frame
    # ends 100 us before that read, so ours comes after it: nothing is taken, and the hold timed to 0xFD
    # never runs. The stale echo places the read, and the hold moves to it.
    read = RADAR + RADAR_US + 100
    bus = Bus(self, radar_phase=RADAR, beacon_phase=read - READ_Q4_US, read_us=READ_Q4_US)
    for n in range(700):
      self.assertEqual(1, bus.cycle(n, op_accel_raw=ramp(n)))
    self.assertEqual((1, 1), (tel.read, tel.read_moves))
    first = bus.held[0]
    self.assertLess(first, 200)  # the tracker locks (~100 cycles), the echo goes stale, the read is found
    self.assertEqual(list(range(first, 700)), bus.held)
    self.assertEqual([], [n for n in bus.stale if n >= first])
    self.assertEqual(tel.holds, tel.hold_hits)
    self.assertLessEqual(max(bus.hold_frames), 10)  # from just ahead of the radar's frame to just past the read

  def test_a_read_outside_the_burst_needs_no_hold_with_the_radar_clear_of_it(self):
    read = RADAR + 12000
    bus = Bus(self, radar_phase=RADAR, beacon_phase=read - READ_Q4_US, read_us=READ_Q4_US)
    for n in range(400):
      self.assertEqual(1, bus.cycle(n, op_accel_raw=ramp(n)))
    self.assertEqual((0, 0, 0), (tel.read, tel.read_moves, tel.holds))
    self.assertEqual([], bus.stale)

  def test_a_stale_echo_the_burst_read_explains_does_not_move_the_read(self):
    # q = 19 with the hold switched off by a bus error each cycle: the radar's frame gets in ahead of the burst
    # and the echo goes stale, but the read that explains it is the one the hold is already timed to.
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100)
    for n in range(400):
      hw_errors.value += 1
      self.assertEqual(1, bus.cycle(n, op_accel_raw=ramp(n)))
    self.assertGreater(len(bus.stale), 300)
    self.assertEqual((0, 0), (tel.read, tel.read_moves))

  def test_no_hold_with_the_radar_clear_of_the_beacon(self):
    for name, beacon in (("ours is long done before 0xFD", RADAR + RADAR_US + 3500),
                         ("the burst keeps the radar's frame anyway", RADAR - 1000),
                         ("half a period apart", RADAR + 10000)):
      with self.subTest(name):
        configure(RADAR_RACE)
        bus = Bus(self, radar_phase=RADAR, beacon_phase=beacon)
        self.run_bus(bus, 300)
        self.assertEqual(0, tel.holds)
        self.assertEqual([], bus.stale)

  def test_the_radar_drifting_across_the_beacon_is_never_read(self):
    # The radar runs 0.5 us a cycle fast against the PCM, so its frame comes up on 0xFD from
    # behind the burst, crosses it and moves clear: about 3000 cycles in the hold's window, every
    # one resting on a prediction from before it.
    bus = Bus(self, radar_phase=RADAR + 3000, beacon_phase=RADAR, radar_per=PERIOD - 0.5, beacon_per=PERIOD)
    self.run_bus(bus, 12000)
    self.assertGreater(tel.holds, 1500)
    # the first cycle the radar gets in ahead of the burst is seen before it can be predicted
    self.assertLessEqual(len(bus.stale), 2)
    self.assertLess(tel.hold_misses, 5)
    self.assertLess(abs(tel.sender_per_q8 / 256 - (PERIOD - 0.5)), 0.05)

  # The PCM's CRZ_EVENTS goes out on its 5 ms transmit tick, 2.6-4.6 ms after 0xFD on PW67-188K2-E, the DSC's 0x21E
  # near it. A hold timed to the read 6.2 ms after 0xFD that held them back ended cruise (route
  # ff7df7d6f9c3403b/00000043, FCW_ALARM 6): the hold waits for them instead.
  KEEP_AFTER_TICK, DSC_AFTER_TICK, PW67_READ, KEEP_JITTER = 2600, 3000, 6226, 2000
  HELD_BACK_US = 1000   # a kept frame starting this much after it was due was held back (the radar's frame and ours: ~0.7 ms)

  def drift_across_the_kept_frames(self, cycles=10500, keep=True):
    """The radar drifting 1 us a cycle from 3.5 ms ahead of 0xFD's tick, unheld while the panda learns its period, to
    past the read; the read seeded as measured."""
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + 3500, radar_per=PERIOD + 1, read_us=self.PW67_READ,
              keep_us=self.KEEP_AFTER_TICK if keep else None, dsc_us=self.DSC_AFTER_TICK if keep else None,
              keep_jitter=self.KEEP_JITTER)
    lib.race_cal_seed(self.PW67_READ, 1, 200)  # RACE_READ_TIMED
    for n in range(cycles):
      self.assertEqual(1, bus.cycle(n, op_accel_raw=ramp(n)))
    return bus

  def held_back(self, bus, addr):
    held = set(bus.held)
    return [n for n, a, due, start, _, _ in bus.keep_log if a == addr and n in held and start - due > self.HELD_BACK_US]

  def test_a_hold_never_holds_back_the_pcms_frames(self):
    # Across the drift every hold that would start ahead of CRZ_EVENTS or 0x21E waits for it. Where the radar's frame
    # gets the bus first meanwhile, ours follows it and is still the one read.
    bus = self.drift_across_the_kept_frames()
    self.assertGreater(tel.holds, 1500)
    self.assertGreater(tel.keep_waits, 300)
    self.assertGreater(tel.keep_yields, 0)
    # one due right at the latest start the read allows, kept back by the radar's frame and ours, may still be caught
    self.assertLessEqual(len(self.held_back(bus, CRZ_EVENTS)) + len(self.held_back(bus, DSC_BRAKE)), 2)
    self.assertLessEqual(len(bus.stale), 1)
    self.assertLessEqual(tel.hold_misses, 1)

  def test_a_hold_timed_to_a_read_ends_when_planned(self):
    # The radar's frame due 300 us ahead of a read on a free bus: held every cycle, to 300 us past the read plus
    # the read's half width. The hold frame on the bus then is the last: the three still pending behind it are
    # dropped, not sent one after another with the radar's frame, the PCM's and the DSC's waiting behind them.
    # With the panda hearing late that a frame has gone, the next is on the bus by then and is the last instead.
    half = 200
    for name, late, last in (("at once", 0, 1), ("late", 100, 2)):
      with self.subTest(heard=name):
        configure(RADAR_RACE)
        bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + 300 - self.PW67_READ, read_us=self.PW67_READ,
                  irq_late=lambda n, late=late: late)
        lib.race_cal_seed(self.PW67_READ, 1, half)  # RACE_READ_TIMED
        past = []
        for n in range(400):
          self.assertEqual(1, bus.cycle(n, op_accel_raw=ramp(n)))
          if bus.held and bus.held[-1] == n:
            read = int(n * PERIOD + RADAR + 300)
            past.append(bus.radar_start - read)  # the radar's frame starts as the last hold frame leaves
        self.assertGreater(len(past), 250)
        self.assertEqual([], bus.stale[150:])
        self.assertGreater(min(past), 0)  # held past the read
        self.assertLessEqual(max(past), 300 + half + last * (HOLD_US + 6) + 50)

  def test_kept_frames_change_nothing_a_hold_never_reaches(self):
    # The burst's hold (q = 19) and one timed 4 ms before 0xFD (q = 4, PXFG and PXM7) both end long before CRZ_EVENTS
    # is due: the same holds, hits and reads with the kept frames on the bus as without them, and nothing kept.
    for name, beacon, read in (("burst", RADAR + RADAR_US + 100, READ_US),
                               ("timed 4 ms before 0xFD", RADAR + RADAR_US + 100 - READ_Q4_US, READ_Q4_US)):
      with self.subTest(name):
        runs = []
        for keep in (None, self.KEEP_AFTER_TICK):
          configure(RADAR_RACE)
          bus = Bus(self, radar_phase=RADAR, beacon_phase=beacon, read_us=read, keep_us=keep,
                    dsc_us=None if keep is None else self.DSC_AFTER_TICK, keep_jitter=self.KEEP_JITTER)
          for n in range(700):
            self.assertEqual(1, bus.cycle(n, op_accel_raw=ramp(n)))
          runs.append((tel.holds, tel.hold_hits, tel.hold_misses, tel.read, tel.read_moves, bus.held, bus.stale))
          self.assertEqual((0, 0, 0, 0), (tel.keep_waits, tel.keep_late, tel.keep_caught, tel.keep_yields))
        self.assertGreater(runs[0][0], 500)
        self.assertEqual(runs[0], runs[1])
        self.assertEqual([], self.held_back(bus, CRZ_EVENTS))

  def test_a_kept_frame_that_stops_does_not_stop_the_hold(self):
    # CRZ_EVENTS and 0x21E learned, then gone (the PCM stops sending): the hold waits for them only until just ahead of
    # the radar's frame, or starts early for nothing, and the read is still covered.
    bus = self.drift_across_the_kept_frames(cycles=9300)
    held = tel.holds
    bus.keep_us = bus.dsc_us = None
    for n in range(9300, 9700):
      self.assertEqual(1, bus.cycle(n, op_accel_raw=ramp(n)))
    self.assertGreater(tel.holds - held, 350)
    self.assertEqual([], [n for n in bus.stale if n >= 9300])

  def test_probe_overrides_need_the_probe_slot(self):
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100)
    lib.race_probe_set(0, 1)  # never hold: refused without RACE_PROBE
    self.run_bus(bus, 100)
    self.assertGreater(tel.holds, 0)
    self.assertEqual(0, tel.probe)

  def test_probe_can_switch_the_hold_off(self):
    configure(RADAR_RACE | RACE_PROBE, allowed=False, moving=False)
    lib.race_probe_set(0, 1)
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100)
    self.run_bus(bus, 100, op_accel_raw=4095 + 300, radar_active=False)  # parked, radar's ACC off
    self.assertEqual(1, tel.probe)
    self.assertEqual(0, tel.holds)

  def test_a_bus_error_pauses_the_holds(self):
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100)
    self.run_bus(bus, 100)
    holds = tel.holds
    self.assertGreater(holds, 20)
    hw_errors.value += 3
    self.run_bus(bus, 340, start=100)  # the race itself goes on
    self.assertLessEqual(tel.holds, holds + 1)  # at most the one already armed
    self.assertEqual(3, tel.bus_errors)
    self.assertEqual(1, tel.hold_paused)
    self.run_bus(bus, 440, start=340)
    self.assertEqual(0, tel.hold_paused)
    self.assertGreater(tel.holds, holds + 50)

  def test_one_bus_error_alone_leaves_the_holds_on(self):
    # an error now and then is a car's bus as it is: even 0.5 s unheld loses the race with the radar on the read.
    # Two a second apart too (tester e35248afdcdb8f0f, drive 000000bd: two in 30 s paused the holds and ended cruise);
    # three within a second is trouble, all at once or not.
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100)
    self.run_bus(bus, 100)
    holds = tel.holds
    hw_errors.value += 1
    self.run_bus(bus, 160, start=100)
    self.assertEqual(0, tel.hold_paused)
    self.assertGreaterEqual(tel.holds, holds + 59)
    for n in range(160, 600, 55):
      hw_errors.value += 2
      self.run_bus(bus, n + 55, start=n)
      self.assertEqual(0, tel.hold_paused)
    n += 55
    self.assertGreaterEqual(tel.holds, holds + n - 101)
    for more in range(3):
      hw_errors.value += 1
      self.run_bus(bus, n + 10, start=n)
      n += 10
      self.assertEqual(int(more == 2), tel.hold_paused)
    self.run_bus(bus, n + 260, start=n)
    self.assertEqual(0, tel.hold_paused)

  def test_one_bus_error_with_the_radar_on_a_timed_read_loses_nothing(self):
    # the SHBT-188K2-F's read sits mid-cycle, clear of the burst; with the radar's frame just ahead of it every cycle
    # needs the hold, so a pause of any length lets the radar's frame be read
    read = RADAR + RADAR_US + 100
    bus = Bus(self, radar_phase=RADAR, beacon_phase=read - READ_Q4_US, read_us=READ_Q4_US)
    for n in range(400):
      self.assertEqual(1, bus.cycle(n, op_accel_raw=ramp(n)))
    self.assertEqual(1, tel.read)
    stale = len(bus.stale)
    hw_errors.value += 1
    for n in range(400, 500):
      self.assertEqual(1, bus.cycle(n, op_accel_raw=ramp(n)))
    self.assertEqual(stale, len(bus.stale))
    self.assertEqual(list(range(400, 500)), bus.held[-100:])

  # The SHBT-188K2-F's read: measured 13.8 ms after 0xFD on tester e35248afdcdb8f0f's drives, and up to 1.1 ms later
  # than that on some cycles, as its 4 ms task slips. It acts on a repeated counter, so one read of the radar's frame is
  # the radar's accel. With that frame starting 0.5 to 1.1 ms after the measured read about one read in 40 took it
  SHBT_READ, SHBT_HALF = 13800, 200

  def shbt(self, start, late=0.08, drift=1.0, **kw):
    """The radar's frame starting this long after the read and drifting on, the read measured and seeded."""
    configure(RADAR_RACE)
    rng = random.Random(5)
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR - start - self.SHBT_READ, radar_per=PERIOD + drift, read_us=self.SHBT_READ,
              read_late=lambda n: rng.uniform(0, 1100) if rng.random() < late else 0, takes_repeats=True, **kw)
    lib.race_cal_seed(self.SHBT_READ, 1, self.SHBT_HALF)
    return bus

  def test_a_read_that_comes_late_is_held_for_from_the_first_one_lost(self):
    bus = self.shbt(start=300)
    seen = None
    for n in range(1500):  # to 1.8 ms after the read: past where a late one reaches
      self.assertEqual(1, bus.cycle(n, op_accel_raw=ramp(n)))
      if seen is None and tel.read_over == 1200:
        seen = n
    # none is lost once the echo has told of one: five of the radar's echoes in a second end cruise
    self.assertIsNotNone(seen)
    self.assertEqual([], [n for n in bus.stale if n > seen])
    self.assertLess(tel.echo_stale, 5)
    # and it lasts: the radar's frame back there later loses nothing, nor on its way there
    bus.radar_phase -= 1500 + 3500
    for n in range(1500, 6500):
      self.assertEqual(1, bus.cycle(n, op_accel_raw=ramp(n)))
    self.assertEqual([], [n for n in bus.stale if n > 1530])
    # no hold is longer than one could be before: with the radar's frame due over 3 ms ahead of the read it starts late, and
    # that frame then goes first with ours behind it, well ahead of the read
    self.assertLessEqual(tel.hold_misses, tel.hold_cut + 1)
    self.assertLessEqual(tel.hold_span_max, 4000 + max(tel.sender_early, tel.sender_jitter))

  def test_a_read_on_time_is_held_for_no_longer(self):
    # the same crossing, the read never late: nothing lost, and the hold as short as ever
    bus = self.shbt(start=-3000, late=0)
    for n in range(5000):
      self.assertEqual(1, bus.cycle(n, op_accel_raw=ramp(n)))
    self.assertEqual(([], 300), ([n for n in bus.stale if n > 30], tel.read_over))
    # nor for what a race loses for another reason: no holds (a burst of bus errors) with the radar's frame on the read
    bus = self.shbt(start=-300, late=0, drift=0)
    for n in range(600):
      if n == 300:
        hw_errors.value += 3
      self.assertEqual(1, bus.cycle(n, op_accel_raw=ramp(n)))
    self.assertGreater(tel.echo_stale, 100)
    self.assertEqual(300, tel.read_over)

  def test_a_mode_change_forgets_a_late_read(self):
    bus = self.shbt(start=700, drift=0)
    for n in range(300):
      bus.cycle(n, op_accel_raw=ramp(n))
    self.assertEqual(1200, tel.read_over)
    bus = self.shbt(start=3000, late=0, drift=0)
    for n in range(100):
      bus.cycle(n, op_accel_raw=ramp(n))
    self.assertEqual(300, tel.read_over)

  def test_the_error_pause_runs_out_while_the_race_is_idle(self):
    # Errors at a stop, then cruise off for a while: the holds are back as soon as it engages again
    # (tester e35248afdcdb8f0f, drive 0000009f: the pause had waited for the race and the radar took the PCM).
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100)
    self.run_bus(bus, 100)
    hw_errors.value += 3
    self.run_bus(bus, 110, start=100)
    self.assertEqual(1, tel.hold_paused)
    for n in range(110, 1800):  # 34 s without a race: openpilot sends nothing
      bus.cycle(n, op_accel_raw=None)
    self.assertEqual(0, tel.hold_paused)
    holds = tel.holds
    self.run_bus(bus, 1900, start=1800)
    self.assertGreater(tel.holds, holds + 80)
    # and one error now is alone: the three at the stop are long past
    hw_errors.value += 1
    self.run_bus(bus, 1905, start=1900)
    self.assertEqual(0, tel.hold_paused)

  def test_a_hold_outlasts_a_late_interrupt(self):
    # The hold frames are queued again from the interrupt that says one left the bus. Owner's car, drive 000001f9:
    # with two buffers the radar's frame got the bus three to eight frames into a hold, whenever that interrupt
    # ran a frame's time late. With four, it has to run three frames late.
    for late, clean in ((0, True), (400, True), (850, True), (1300, False)):
      with self.subTest(late=late):
        configure(RADAR_RACE)
        # the radar's frame due 2.4 ms ahead of 0xFD: a hold of eleven frames every cycle
        bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + 2400, irq_late=lambda n, late=late: late)
        self.run_bus(bus, 300, op_accel_raw=4000)
        self.assertGreater(tel.holds, 200)
        if clean:
          self.assertEqual((0, 0, []), (tel.hold_misses, tel.hold_slips, bus.stale))
        else:
          self.assertGreater(tel.hold_slips, 200)  # and it is counted when it does
          self.assertEqual(tel.hold_misses, tel.hold_slips)

  def test_a_hold_starts_earlier_once_the_radar_has_been_early(self):
    # Another sender's frame sits ahead of the radar's while the schedule is learned, so every start the prediction
    # rests on is that frame late. When it moves off, the radar's frame starts 260 us early: ahead of a hold that
    # leads by 200 (owner's car, drive 000001f9: the radar's frame starting within 70 us of the hold). What the bus
    # has been seen to do is added to the lead, so the second time the hold is there first.
    blocked = lambda n: 260 if (n < 60) or (200 <= n < 550) else 0  # noqa: E731
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + 2400, radar_late=blocked)
    self.run_bus(bus, 200, op_accel_raw=4000)
    self.assertEqual((1, 0), (tel.hold_misses, tel.hold_slips))
    self.assertGreater(tel.sender_early, 20)
    hw_errors.value += 3  # no holds for 5 s: the prediction rests on the late starts again
    self.run_bus(bus, 700, start=200, op_accel_raw=4000)
    self.assertGreater(tel.sender_jitter, 200)
    self.assertEqual((1, 0), (tel.hold_misses, tel.hold_slips))
    self.assertEqual([], [n for n in bus.stale if n >= 480])

  def test_a_hold_too_long_starts_late_instead_of_not_at_all(self):
    # the radar's frame due 3.12 ms ahead of 0xFD: the hold from the lead to past the beacon is over the 4 ms the
    # bus may be held. It used to be left out, and whatever followed the radar's frame decided the read.
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + 3120)
    self.run_bus(bus, 300, op_accel_raw=4000)
    self.assertGreater(tel.hold_cut, 200)
    self.assertGreater(tel.hold_hits, 200)
    self.assertEqual((0, []), (tel.hold_misses, bus.stale))
    longest = 4000 + max(tel.sender_early, tel.sender_jitter)  # and that much longer for the lead the bus taught
    self.assertLessEqual(max(bus.hold_frames) * (HOLD_US + 6), longest + HOLD_US)
    self.assertTrue(4000 <= tel.hold_span_max <= longest < 4100)

  def test_a_hold_reaches_as_far_with_the_lead_the_bus_taught(self):
    # Owner's car, drive 000001fb: the radar's frame starts up to 0.8 ms late from one cycle to the next, the lead
    # grew to 0.9 ms, and the 4 ms a hold may last then started it behind a frame due 3.3 ms ahead of 0xFD. The
    # longest hold grows by the lead, so the frame is held as far ahead of the beacon as with none.
    rng = random.Random(3)
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + 3100, radar_late=lambda n: rng.randint(0, 800))
    self.run_bus(bus, 1500, op_accel_raw=4000)
    self.assertGreater(tel.sender_jitter, 700)
    self.assertGreater(tel.holds, 1300)
    self.assertLess(tel.hold_misses, 15)   # was 1 in 3 of these
    self.assertTrue(4700 < tel.hold_span_max <= 5000)
    self.assertEqual([], [n for n in bus.stale if n >= bus.held[0]])

  def test_a_drive_counts_the_echoes_that_were_not_ours(self):
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100)
    for n in range(300):
      bus.cycle(n, op_accel_raw=ramp(n))
    self.assertGreater(tel.echo_frames, 250)
    first = bus.held[0]  # the schedules lock, then every frame is held
    self.assertEqual([], [n for n in bus.stale if n >= first])
    self.assertLessEqual(tel.echo_stale, first)
    self.assertGreater(tel.gap_max, 400)
    for n in range(300, 600):
      hw_errors.value += 1  # no hold: the radar's frame gets in ahead of the burst
      bus.cycle(n, op_accel_raw=ramp(n))
    self.assertGreater(tel.echo_stale, 200)

  def test_a_hold_stops_without_the_beacon(self):
    # 0xFD never comes: the hold frames stop on their own, well inside the hold's 4 ms
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100)
    self.run_bus(bus, 100)
    self.assertTrue(timer_armed[1])
    t = timer_at[1]
    bus.at(t)
    timer_armed[1] = 0
    lib.race_timer_hold()
    frames = 0
    while hw_pending.value & HOLD_BUFS:
      t += HOLD_US + 6
      bus.at(t)
      lib.race_test_tx_done(hold_buf(hw_pending.value & HOLD_BUFS), t)
      frames += 1
      self.assertLess(frames, 24)
    self.assertLessEqual(frames * (HOLD_US + 6), 4000)

  # The angle EPS's feedback (0x6B2) against the hold. Owner's car, drive 00000200: holds every cycle for 30 s at a
  # time, the read timed 9 ms after 0xFD; a quarter of the 0x6B2s lost and gaps past the panda's 48 ms steering gate,
  # steering refused. This bus: other senders' traffic at about 55 % and a burst every 100 ms; holds up to 5 ms.
  def feedback_bus(self, fb, beacon_off=3100):
    rng = random.Random(3)
    return Bus(self, radar_phase=RADAR, beacon_phase=RADAR + beacon_off, radar_late=lambda n: rng.randint(0, 800), fb=fb)

  def test_holds_starve_the_feedback_the_panda_does_not_hear(self):
    fb = Feedback(RADAR + 5000, bg_per=450, burst_n=16, heard=False)
    bus = self.feedback_bus(fb)
    self.run_bus(bus, 1500, op_accel_raw=4000)
    self.assertGreater(tel.holds, 1400)
    self.assertGreater(fb.max_gap(after=RADAR + bus.held[0] * PERIOD), STEER_GATE_US + 10000)
    self.assertEqual((0, 0), (tel.guard_skips, tel.guard_gap_max))

  def test_a_hold_is_left_out_when_the_feedback_is_late(self):
    for phase in (0, 5000):
      with self.subTest(phase=phase):
        configure(RADAR_RACE)
        fb = Feedback(RADAR + phase, bg_per=450, burst_n=16)
        bus = self.feedback_bus(fb)
        self.run_bus(bus, 1500, op_accel_raw=4000)  # ours after every radar frame all the same
        after = RADAR + bus.held[0] * PERIOD
        # inside three periods on this load, a period short of the steering gate
        self.assertLess(fb.max_gap(after=after), 3 * EPS_PER)
        self.assertGreater(tel.guard_skips, 200)
        self.assertLess(tel.guard_skips, tel.holds / 3)  # about once a burst
        self.assertEqual(0, tel.hold_misses)  # a hold left out is not a hold lost
        self.assertTrue(0 < tel.guard_late and tel.guard_gap_max < 3 * EPS_PER < STEER_GATE_US)

  def test_the_feedback_on_time_never_stops_a_hold(self):
    held = []
    for heard in (False, True):
      configure(RADAR_RACE)
      bus = self.feedback_bus(Feedback(RADAR + 5000, bg_per=700, heard=heard))
      self.run_bus(bus, 1000, op_accel_raw=4000)
      held.append(bus.held)
    self.assertEqual(held[0], held[1])
    self.assertGreater(len(held[1]), 900)
    self.assertEqual(0, tel.guard_skips)
    self.assertLess(tel.guard_gap_max, 24000)

  def test_never_two_at_risk_cycles_unheld(self):
    # A feedback frame only every 38 ms (the bus free): the guard would leave out both holds of a cycle pair now and
    # then, and the second runs. A hold after one left out runs whatever the feedback's age.
    bus = self.feedback_bus(Feedback(RADAR + 5000, bg_per=0, per=38000))
    skipped = []
    for n in range(1500):
      skips = tel.guard_skips
      self.assertEqual(1, bus.cycle(n, op_accel_raw=4000))
      if tel.guard_skips != skips:
        skipped.append(n)
    self.assertGreater(len(skipped), 100)
    self.assertGreater(tel.guard_kept, 20)
    self.assertEqual([], [n for n in skipped if n + 1 in skipped])

  def test_a_hold_left_out_costs_one_read_of_our_last_frame(self):
    # The radar's frame due just ahead of 0xFD: unheld, the PCM reads it, a repeat of ours, and keeps our last frame
    # (the radar's value never). Heavy load: the feedback late at a fifth of the holds. Never two such reads in a
    # row, and ours after every radar frame.
    fb = Feedback(RADAR + 5000, bg_per=400, burst_n=20)
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100, fb=fb)
    self.run_bus(bus, 1000, op_accel_raw=4000)
    first = bus.held[0]
    stale = [n for n in bus.stale if n >= first]
    self.assertGreater(len(stale), 100)
    self.assertEqual([], [n for n in stale if n + 1 in stale])
    self.assertLessEqual(len(stale), tel.guard_skips)
    self.assertLess(tel.guard_skips, 300)

  def test_the_guard_is_off_once_the_feedback_stops(self):
    # The EPS stops sending (lateral off): within the guard's 60 ms every at-risk cycle is held again.
    fb = Feedback(RADAR + 5000, bg_per=450, burst_n=16)
    bus = self.feedback_bus(fb)
    self.run_bus(bus, 600, op_accel_raw=4000)
    self.assertGreater(tel.guard_skips, 0)
    fb.heard = False
    skips = tel.guard_skips
    self.run_bus(bus, 1200, start=600, op_accel_raw=4000)
    self.assertLessEqual(tel.guard_skips, skips + 2)
    self.assertEqual(list(range(603, 1200)), [n for n in bus.held if n >= 603])

  def test_the_guard_outlives_the_steering_gate(self):
    # The guard must be on for every hold that starts while steering is still allowed: its live window past the
    # panda's steering gate, here and in the opendbc this panda is built with.
    def define(path, name):
      with open(path) as f:
        return int(re.search(rf"#define {name}\s+(\d+)", f.read()).group(1))
    live = define(os.path.join(os.path.dirname(__file__), "..", "board", "drivers", "race_bus_hold.h"), "RACE_GUARD_LIVE_US")
    gate = define(os.path.join(opendbc.INCLUDE_PATH, "opendbc", "safety", "modes", "mazda_angle.h"), "MAZDA_ANGLE_FB_MAX_AGE")
    self.assertLessEqual(gate, STEER_GATE_US)
    self.assertGreater(live, STEER_GATE_US)

  def test_no_feedback_no_guard(self):
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + 3100)
    self.run_bus(bus, 300, op_accel_raw=4000)
    self.assertGreater(tel.holds, 200)
    self.assertEqual((0, 0, 0, 0), (tel.guard_skips, tel.guard_kept, tel.guard_late, tel.guard_gap_max))

  def test_a_stopped_car_is_held_after_openpilot_and_controls_have_gone(self):
    # openpilot holds a stop and dies: its last request goes stale, and three seconds on the heartbeat ends controls
    # with the radar still in ACC. The race goes on, each frame the hold (opendbc mazda_race_build), until the car moves.
    lib.race_test_set_state(True, False)
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + 9000)
    self.run_bus(bus, 50, op_accel_raw=4096 - 1024)
    self.run_bus(bus, 200, start=50, op_accel_raw=None)
    lib.race_test_set_state(False, False)
    self.run_bus(bus, 400, start=200, op_accel_raw=None)
    self.assertEqual(4096 - 1024, bus.ours_raw)
    lib.race_test_set_state(False, True)
    self.assertEqual(0, bus.cycle(400, op_accel_raw=None))
    # and that was the race: stopped again, nothing sends without a request under controls
    lib.race_test_set_state(False, False)
    for n in range(401, 420):
      self.assertEqual(0, bus.cycle(n, op_accel_raw=None))

  def test_nothing_starts_a_race_without_controls(self):
    # stopped with the radar in ACC and controls off: the one request the tx hook lets through (no accel) races nothing
    lib.race_test_set_state(False, False)
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + 9000)
    for n in range(200):
      self.assertEqual(0, bus.cycle(n, op_accel_raw=4096))

  def test_probe_skips_a_fire(self):
    configure(RADAR_RACE | RACE_PROBE, allowed=False, moving=False)
    lib.race_probe_set(0, 1)
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + 10000)
    sent = []
    for n in range(40):
      if n == 20:
        lib.race_probe_skip(1)
      sent.append(bus.cycle(n, op_accel_raw=4095 + 300, radar_active=False))
    self.assertEqual([1] * 20 + [0] + [1] * 19, sent)

  def test_probe_skip_needs_the_probe(self):
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + 10000)
    self.run_bus(bus, 10)
    lib.race_probe_skip(5)
    self.run_bus(bus, 20, start=10)


RACE_BUF_SHADOW = 5
SHADOW_MAX_AGE_US = 250_000


def crz_ctrl(lead_distance, base="0801a20000001000"):
  """A CRZ_CTRL; the default base is the radar's own with CRZ_ACTIVE set and no lead."""
  d = bytearray.fromhex(base)
  d[2] = (d[2] & 0x7F) | (0x80 if lead_distance else 0)
  d[3] = (d[3] & 0x1F) | (lead_distance << 5)
  return bytes(d)


class TestShadow(unittest.TestCase):
  """The shadow slot on Mazda's CRZ_CTRL: openpilot's frame is kept, and each of the radar's frames
  is followed by a copy carrying openpilot's lead, out of its own dedicated buffer. Which copy is
  built is the mode's (opendbc test_mazda.py); these test the plumbing."""

  def setUp(self):
    self.configure(RADAR_RACE)

  def configure(self, param):
    configure(param)
    self.drain()
    timer.value = 1_000_000

  def tearDown(self):
    self.drain()  # a blocked frame comes back on the rx queue

  @staticmethod
  def drain():
    for q in (lib.tx1_q, lib.rx_q):
      while lib.can_pop(q, ctypes.byref(CANPacket())):
        pass

  def ask(self, lead_distance):
    lib.can_send(ctypes.byref(libpanda_py.make_CANPacket(CRZ_CTRL, 0, crz_ctrl(lead_distance, "0000000000000000"))), 0, False)

  def radar(self, lead_distance, addr=CRZ_CTRL, bus=0):
    """The radar's frame on the bus; the copy the panda sent after it, or None. The copy then leaves the bus."""
    n = hw_log_n.value
    lib.shadow_test_rx(ctypes.byref(libpanda_py.make_CANPacket(addr, bus, crz_ctrl(lead_distance))), bus)
    if hw_log_n.value == n:
      return None
    self.assertEqual(n + 1, hw_log_n.value)
    f = hw_log[n % 64]
    self.assertEqual((RACE_BUF_SHADOW, 0, CRZ_CTRL, 0, 8), (f.buf, f.bus, f.addr, f.extended, f.len))
    lib.race_test_tx_done(RACE_BUF_SHADOW, timer.value + 300)
    return bytes(f.data)

  def test_openpilots_frame_is_kept_not_queued(self):
    self.ask(2)
    self.assertFalse(lib.can_pop(lib.tx1_q, ctypes.byref(CANPacket())))

  def test_the_radars_frame_is_followed_by_openpilots_lead(self):
    self.ask(2)
    self.assertEqual(crz_ctrl(2), self.radar(0))
    self.assertEqual(crz_ctrl(2), self.radar(0))  # every one of them

  def test_nothing_without_openpilots_frame(self):
    self.assertIsNone(self.radar(0))

  def test_only_the_slots_frame_on_its_bus(self):
    self.ask(2)
    self.assertIsNone(self.radar(0, addr=CRZ_INFO))
    self.assertIsNone(self.radar(0, bus=2))

  def test_a_pending_copy_is_not_replaced(self):
    self.ask(2)
    n = hw_log_n.value
    lib.shadow_test_rx(ctypes.byref(libpanda_py.make_CANPacket(CRZ_CTRL, 0, crz_ctrl(0))), 0)
    lib.shadow_test_rx(ctypes.byref(libpanda_py.make_CANPacket(CRZ_CTRL, 0, crz_ctrl(0))), 0)
    self.assertEqual(n + 1, hw_log_n.value)
    lib.race_test_tx_done(RACE_BUF_SHADOW, timer.value)

  def test_the_copys_time_behind_the_radars_frame_is_counted(self):
    # how long each cycle the radar's frame is the newest CRZ_CTRL on the bus: until ours has left it
    self.ask(2)
    for after in (300, 450, 1001, 2500, 1900):
      timer.value += 20_000
      lib.shadow_test_rx(ctypes.byref(libpanda_py.make_CANPacket(CRZ_CTRL, 0, crz_ctrl(0))), 0)
      lib.race_test_tx_done(RACE_BUF_SHADOW, timer.value + after)
      self.ask(2)
    self.assertEqual((5, 300 + 450 + 1001 + 2500 + 1900, 3, 1, 2500, 0),
                     (tel.shadow_sent, tel.shadow_us, tel.shadow_1ms, tel.shadow_2ms, tel.shadow_max, tel.shadow_lost))
    # one still pending at the radar's next frame: that cycle has no copy, and the late one counts from its own frame
    timer.value += 20_000
    first = timer.value
    lib.shadow_test_rx(ctypes.byref(libpanda_py.make_CANPacket(CRZ_CTRL, 0, crz_ctrl(0))), 0)
    timer.value += 20_000
    lib.shadow_test_rx(ctypes.byref(libpanda_py.make_CANPacket(CRZ_CTRL, 0, crz_ctrl(0))), 0)
    lib.race_test_tx_done(RACE_BUF_SHADOW, first + 20_400)
    self.assertEqual((6, 1, 20_400), (tel.shadow_sent, tel.shadow_lost, tel.shadow_max))
    # a copy that was never built is none: nothing counted when the radar agrees
    self.ask(0)
    timer.value += 20_000
    self.assertIsNone(self.radar(0))
    self.assertEqual(6, tel.shadow_sent)
    # and a mode change starts over
    self.configure(RADAR_RACE)
    self.assertEqual((0, 0, 0, 0), (tel.shadow_sent, tel.shadow_us, tel.shadow_max, tel.shadow_lost))

  def test_the_copy_leaves_the_race_buffers_alone(self):
    self.ask(2)
    self.radar(0)  # checks the copy's buffer
    self.assertEqual(0, hw_pending.value)

  def test_a_stale_frame_is_forgotten_for_good(self):
    self.ask(2)
    timer.value += SHADOW_MAX_AGE_US - 1
    self.assertEqual(crz_ctrl(2), self.radar(0))
    timer.value += 1
    self.assertIsNone(self.radar(0))
    timer.value += (1 << 32) - SHADOW_MAX_AGE_US  # the timer wraps back to openpilot's frame
    self.assertIsNone(self.radar(0))
    self.ask(2)
    self.assertEqual(crz_ctrl(2), self.radar(0))

  def test_a_mode_change_forgets_the_frame(self):
    self.ask(2)
    self.configure(RADAR_RACE)
    self.assertIsNone(self.radar(0))

  def test_leaving_the_race_forgets_the_frame(self):
    self.ask(2)
    self.assertEqual(0, lib.set_safety_hooks(CarParams.SafetyModel.mazda, 0))
    self.assertIsNone(self.radar(0))
    self.assertEqual(0, lib.set_safety_hooks(CarParams.SafetyModel.mazda, RADAR_RACE))
    lib.race_test_set_state(True, True)
    self.assertIsNone(self.radar(0))

  def test_no_slot_without_the_race(self):
    self.configure(0)
    self.ask(2)  # not in the stock tx list: blocked
    self.assertFalse(lib.can_pop(lib.tx1_q, ctypes.byref(CANPacket())))
    self.assertIsNone(self.radar(0))


if __name__ == "__main__":
  unittest.main()
