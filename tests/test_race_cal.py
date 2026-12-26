"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Measuring the receiver's read before the race is used (board/drivers/race_cal.h) on the Mazda slot, through
libpanda. The bus here runs in continuous time: the radar's CRZ_INFO and the PCM's 0xFD with its burst every
20 ms, a PCM that reads the newest CRZ_INFO at a set time against its own tick (a Mitsubishi), or checks the
newest one every 5 ms and drops a repeat of the last counter it saw (a Denso), and reports what it took in
CRZ_EVENTS a few cycles later, the panda's hold frames, and our frame whenever the panda queues it. The lowest
ID pending goes next.
"""
import ctypes
import glob
import json
import os
import random
import unittest

from opendbc.car.mazda.mazdacan import race_read_wave
from opendbc.car.structs import CarParams
from panda.tests.libpanda import libpanda_py
from panda.tests import test_race
from panda.tests.test_race import (BEACON_US, BURST_US, CRZ_EVENTS, CRZ_INFO, ENGINE, HOLD_BUFS, HOLD_ID, HOLD_US, OURS_US, PERIOD,
                                   RADAR, RADAR_US, RADAR_RACE, Bus, crz_info, hold_buf, hw_log, hw_log_n, hw_pending, lib, ramp,
                                   sdiff, tel, timer, timer_armed, timer_at)

QUEUE_US = 200   # from our frame being queued to its start on a free bus
GAP_US = 6       # between frames
ECHO_AT = 7000   # CRZ_EVENTS, after the PCM's tick
ECHO_EVERY = 50000  # and how often a PX2G renews the accel in it (owner's car, 2026-12-17): every 2nd or 3rd frame
IDLE_RAW = 4095  # the radar's accel with its cruise off
READ_BURST, READ_TIMED, READ_NONE, READ_EVERY = 0, 1, 2, 3
CHECK_US = 5000  # a Denso PCM unpacks CRZ_INFO this often (PW8G and PX2H firmware)
NEEDED, SWEEP, DONE, FAILED = 1, 2, 3, 4
MEASURED, SEED, ECHO = 1, 2, 3

lib.race_timer_fire.argtypes, lib.race_timer_fire.restype = [], None
lib.race_cal_seed.argtypes, lib.race_cal_seed.restype = [ctypes.c_uint32, ctypes.c_uint8, ctypes.c_uint32], None


def wave(n):
  """openpilot's request for the measurement, as the carcontroller sends it (mazdacan.race_read_wave), raw."""
  return round(4096 + race_read_wave(n) * 1024)


class Car:
  """The bus, the radar, the PCM and openpilot's requests. read: the PCM's read, us after its tick (None: it
  checks every frame as it arrives). check_us: it reads that often, from `read` on, and takes the newest frame
  unless its counter repeats the last one it saw there. Counts the reads that took the radar's frame while
  openpilot commands (stale), and frames of ours pending as the radar's next came due (meets: two senders of one ID,
  which on the car is a bit error and both sent again together, sixteen times over, until the panda is error passive).

  blocks: other ECUs' frames about where the radar's is due, which is what keeps it back on a car (fleet: 0.1 to 0.3 ms
  at the median, 1.2 to 1.9 ms one cycle in a hundred) and keeps ours waiting with it. Each is (lead_us, len_us, share,
  per): a frame, or a train of them, len_us long (a number, or (shortest, longest)), on the bus from up to lead_us
  before the radar's frame is due, in that share of the cycles, its own period `per` (None: the radar's, so it stays
  where it is against the radar's frame; another, and it drifts across it).

  A timer armed for a time already past fires at once, as race_hw_timer_arm has it (the compare alone would not match
  until the counter came round, 71 minutes on). The race is to arm none: late_timers counts them."""

  def __init__(self, test, radar_phase, beacon_phase, read=1000, radar_per=PERIOD, beacon_per=PERIOD, op_per=PERIOD,
               echo_lag=3, burst_us=BURST_US, echo=True, train_us=0, echo_every=ECHO_EVERY, radar_jitter=0, seed=0, check_us=0,
               blocks=()):
    self.test = test
    self.blocks = [{"lead": lead, "len": length, "share": share, "per": per or radar_per, "own": per is not None,
                    "base": radar_phase - lead, "due": radar_phase - lead} for lead, length, share, per in blocks]
    self.late_timers, self.timer_was = 0, [None, None]
    self.check_us, self.new, self.seen_ctr = check_us, None, None
    self.read_us, self.echo_lag, self.burst_us, self.echo, self.train_us = read, echo_lag, burst_us, echo, train_us
    self.radar_per, self.beacon_per, self.op_per = radar_per, beacon_per, op_per
    self.now = RADAR - 6000
    self.radar_due, self.tick, self.op_due = radar_phase, beacon_phase, radar_phase - 5000
    self.read_due = beacon_phase + (read if read is not None else 0)
    self.echo_due = beacon_phase + ECHO_AT
    self.echo_every, self.echo_renew, self.echo_raw = echo_every, 0, IDLE_RAW   # the value in CRZ_EVENTS, and when it is next renewed
    self.radar_jitter, self.radar_late, self.rng = radar_jitter, 0, random.Random(seed)   # the bus keeps the radar's frame back, up to this
    self.driving = False     # the radar's cruise is on and openpilot commands
    self.asking = True       # openpilot sends its request
    self.op_n = 0
    self.ctr = 0             # the radar's counter
    self.free_at = 0
    self.on_bus = None       # (kind, end, payload)
    self.pending = {}        # kind -> payload: "fd", "burst", "train", "radar"
    self.ours_at = None      # our frame can start from here
    self.ours_dat = None
    self.seen = 0
    self.last_ctr = None     # the PCM: the last CRZ_INFO counter received,
    self.buf = None          # the newest frame: (raw, repeat, ours),
    self.taken = IDLE_RAW    # the accel it has,
    self.echoes = []         # and the ones CRZ_EVENTS has still to report
    self.echo_log = []       # the echo bytes sent
    self.stale = self.meets = self.sent = self.holds = self.dropped = 0
    self.ours_end = []       # our frames: (end, after the radar's frame's end)
    self.radar_end = 0
    self.cycles = 0

  # ---- the panda
  def at(self, t):
    self.now = t
    timer.value = int(t) & 0xFFFFFFFF

  def drain(self):
    while self.seen < hw_log_n.value:
      f = hw_log[self.seen % 64]
      if f.buf == 0:
        self.test.assertEqual((CRZ_INFO, 0), (f.addr, f.extended))
        self.ours_at, self.ours_dat = self.now + QUEUE_US, bytes(f.data)
        self.sent += 1
      else:
        self.test.assertEqual((HOLD_ID, 1, 8), (f.addr, f.extended, f.len))
      self.seen += 1

  def rx(self, addr, dat):
    lib.race_test_rx(ctypes.byref(libpanda_py.make_CANPacket(addr, 0, dat)), 0)
    self.drain()

  # ---- the PCM
  def pcm_rx(self, dat, ours):
    ctr = dat[6] & 0xF
    raw = ((dat[2] & 0x3) << 11) | (dat[3] << 3) | (dat[4] >> 5)
    if self.check_us:
      self.new = (ctr, raw, ours)  # one buffer: a frame not yet checked is overwritten
      return
    repeat, self.last_ctr = ctr == self.last_ctr, ctr
    if self.read_us is None:
      if not repeat:
        self.taken = raw
    else:
      self.buf = (raw, repeat, ours)

  def pcm_read(self):
    if self.check_us:
      if self.new is not None:
        (ctr, raw, ours), self.new = self.new, None
        repeat, self.seen_ctr = ctr == self.seen_ctr, ctr
        if not repeat:
          self.taken = raw
          self.stale += self.driving and not ours
      return
    if self.read_us is None or self.buf is None:
      return
    raw, repeat, ours = self.buf
    if not repeat:
      self.taken = raw
    if self.driving and not ours:
      self.stale += 1

  # ---- the bus
  def start(self):
    """The frame that takes a free bus now, if one is pending."""
    t = self.now
    hold = hw_pending.value & HOLD_BUFS
    ours = bool(hw_pending.value & 1) and self.ours_at is not None and t >= self.ours_at
    if "fd" in self.pending:
      kind, us = "fd", BEACON_US
    elif "burst" in self.pending:
      kind, us = "burst", self.burst_us - BEACON_US
    elif "train" in self.pending:
      kind, us = "train", self.train_us
    elif "block" in self.pending:
      kind, us = "block", self.pending["block"]
    elif hold:
      kind, us = ("hold", hold_buf(hold)), HOLD_US
    elif "radar" in self.pending:
      kind, us = "radar", RADAR_US
      self.meets += ours
    elif ours:
      kind, us = "ours", OURS_US
    else:
      return False
    self.pending.pop(kind, None)
    self.on_bus = (kind, t + us)
    return True

  def end(self, kind):
    if kind == "fd":
      self.rx(ENGINE, bytes(8))
      self.pending["burst"] = True
    elif kind == "radar":
      self.ctr = (self.ctr + 1) & 0xF
      dat = crz_info(self.ctr, IDLE_RAW, active=self.driving)
      self.radar_end = self.now
      self.pcm_rx(dat, False)
      self.rx(CRZ_INFO, dat)
      self.cycles += 1
    elif kind == "ours":
      self.test.assertEqual((self.ctr + 1) & 0xF, self.ours_dat[6] & 0xF)
      self.pcm_rx(self.ours_dat, True)
      self.ours_end.append((self.now, self.now - self.radar_end))
      self.ours_at = None
      lib.race_test_tx_done(0, int(self.now) & 0xFFFFFFFF)
      self.drain()
    elif isinstance(kind, tuple):
      self.holds += 1
      lib.race_test_tx_done(kind[1], int(self.now) & 0xFFFFFFFF)
      self.drain()

  def run(self, cycles):
    """Until the radar has sent this many more frames."""
    stop = self.cycles + cycles
    while self.cycles < stop:
      if self.on_bus is None and self.now >= self.free_at and self.start():
        continue
      if self.ours_at is not None and not hw_pending.value & 1:
        self.ours_at, self.dropped = None, self.dropped + 1  # the panda took it back
      ev = [(self.tick, 0, "tick"), (self.read_due, 1, "read"), (self.op_due, 2, "op"), (self.echo_due, 3, "echo")]
      if "radar" not in self.pending and (self.on_bus or (None,))[0] != "radar":
        ev.append((self.radar_due, 4, "radar"))
      for b in self.blocks:
        ev.append((b["due"], 4, ("block", b)))
      for i in (0, 1):
        if timer_armed[i]:
          at = timer_at[i]
          ahead = sdiff(at, int(self.now) & 0xFFFFFFFF)
          if ahead < 0 and self.timer_was[i] != at:
            self.late_timers += 1   # armed for a time already past
          self.timer_was[i] = at
          ev.append((self.now + max(ahead, 0), 5 + i, ("timer", i)))
        else:
          self.timer_was[i] = None
      if self.on_bus is not None:
        ev.append((self.on_bus[1], -1, "end"))
      else:
        if self.now < self.free_at:
          ev.append((self.free_at, 9, "free"))
        if self.ours_at is not None and self.ours_at > self.now:
          ev.append((self.ours_at, 9, "free"))
      t, _, what = min(ev, key=lambda e: e[:2])
      self.at(t)
      if what == "end":
        kind, self.on_bus = self.on_bus[0], None
        self.free_at = t + GAP_US
        self.end(kind)
      elif what == "tick":
        self.pending["fd"] = True
        self.tick += self.beacon_per
      elif what == "radar":
        self.pending["radar"] = True
        if self.train_us:
          self.pending["train"] = True
        late = self.rng.randint(0, self.radar_jitter) if self.radar_jitter else 0
        self.radar_due += self.radar_per + late - self.radar_late
        self.radar_late = late
      elif what == "read":
        self.pcm_read()
        self.read_due += self.beacon_per * self.check_us // PERIOD if self.check_us else self.beacon_per
      elif what == "op":
        if self.asking:
          raw = ramp(self.op_n) if self.driving else wave(self.op_n)
          lib.can_send(ctypes.byref(libpanda_py.make_CANPacket(CRZ_INFO, 0, crz_info(0, raw, active=self.driving))), 0, False)
          self.drain()
        self.op_n += 1
        self.op_due += self.op_per
      elif what == "echo":
        self.echoes.append(self.taken)
        if len(self.echoes) > self.echo_lag:
          dat = bytearray(8)
          raw = self.echoes.pop(0)
          if sdiff(self.now, self.echo_renew) >= 0:
            self.echo_raw = raw
            self.echo_renew = self.now + self.echo_every - 1000
          dat[3] = max(0, min(255, round(self.echo_raw / 1024 * 31.75))) if self.echo else 0x55
          self.echo_log.append(dat[3])
          self.rx(CRZ_EVENTS, bytes(dat))
        self.echo_due += self.beacon_per
      elif what[0] == "block":
        b = what[1]
        if self.rng.random() < b["share"]:
          us = b["len"] if isinstance(b["len"], (int, float)) else self.rng.uniform(*b["len"])
          self.pending["block"] = self.pending.get("block", 0) + us
        b["base"] += b["per"]
        b["due"] = b["base"] + (0 if b["own"] else self.rng.uniform(0, b["lead"]))
      elif what != "free":
        timer_armed[what[1]] = 0
        (lib.race_timer_fire if what[1] == 0 else lib.race_timer_hold)()
        self.drain()

  def drive(self, on=True):
    self.driving = on
    lib.race_test_set_state(on, on)

  def unasked(self, cycles=150):
    """Frames openpilot does not ask for a measurement on."""
    self.asking = False
    self.run(cycles)
    self.asking = True

  def drift(self, us):
    """A drive later: the radar's frame this much further on against the PCM, and the panda locked to it again."""
    self.drive()
    self.radar_due += us
    self.run(120)
    self.drive(False)


def configure():
  test_race.configure(RADAR_RACE, allowed=False, moving=False)  # stopped, controls off


# A busy bus at the radar's release (Car blocks): its frame as late as on a tester's PW67
BUSY = ((270, (130, 270), 0.5, None), (270, (300, 700), 0.45, None), (300, (700, 1300), 0.12, None), (300, (1300, 1900), 0.015, None),
        (0, 500, 1.0, 20001.0))


class TestRaceCal(unittest.TestCase):
  def setUp(self):
    configure()

  def measure(self, car, cycles=1500):
    """Stopped with the radar's cruise off, until the measurement ends."""
    for _ in range(cycles // 10):
      car.run(10)
      if tel.cal_state in (DONE, FAILED):
        break
    self.assertEqual(0, car.meets)
    return car.cycles

  def assert_timed(self, read, within=120, seen=1):
    self.assertEqual((DONE, MEASURED, READ_TIMED, seen), (tel.cal_state, tel.cal_source, tel.read, tel.cal_seen))
    self.assertLessEqual(abs(sdiff(tel.read_phase, read % PERIOD)), within)
    # and the bounds it reports hold the read
    self.assertTrue(0 <= (sdiff(read % PERIOD, tel.cal_lo) + 40) % PERIOD <= tel.cal_width + 80, (read % PERIOD, tel.cal_lo, tel.cal_width))

  def race(self, car, cycles=600):
    """Driving: the radar's cruise on, openpilot commanding. Returns the reads that found the radar's frame."""
    car.drive()
    car.run(60)  # the race starts, the echo catches up
    car.stale = 0
    car.run(cycles)
    return car.stale

  def test_places_a_read_on_a_free_bus(self):
    # q = 4: the PCM reads 3.93 ms before 0xFD. The radar's frame is half a period from it.
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 9000, read=-3930)
    cycles = self.measure(car)
    self.assert_timed(-3930)
    self.assertLess(cycles, 400)  # under 8 s from the radar's first frame, 2 s of it the schedules locking
    self.assertIn(tel.cal_lag, (8, 9, 10))  # the echo three cycles behind the read, renewed every 50 ms, still for six frames

  def test_an_echo_renewed_in_every_frame_or_every_50_ms(self):
    # the owner's PX2G renews the accel in CRZ_EVENTS every 50 ms: two or three frames in a row show the same
    # value while it follows ours (drive 000001f8, where frames were judged one by one and it read as no echo)
    for every in (PERIOD, 50000):
      for read in (-3930, -8930, -13930):
        with self.subTest(every=every, read=read):
          configure()
          car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 12000, read=read, echo_every=every)
          cycles = self.measure(car)
          self.assert_timed(read)
          self.assertLess(cycles, 330)  # 6.6 s, 2 s of it the schedules locking, 0.8 s the rhythm
          self.assertEqual(1 if every == PERIOD else 3, tel.cal_renew)

  def test_the_echos_rhythm_is_measured_not_assumed(self):
    # a receiver that renews its echo only every 100 ms, or 160 ms: slower to measure, the same answer. The
    # rhythm is counted over 30 frames, so a slow one comes out a little long, which only waits longer
    for every, renew in ((100000, (5,)), (160000, (8, 9, 10))):
      with self.subTest(every=every):
        configure()
        car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 12000, read=-8930, echo_every=every)
        self.measure(car, cycles=3000)
        self.assert_timed(-8930)
        self.assertIn(tel.cal_renew, renew)

  def test_the_radars_frame_kept_back_by_the_bus_costs_no_placements(self):
    # the owner's car (drive 000001fa): other traffic has the radar's frame end up to 0.8 ms apart from one
    # cycle to the next. A placement the echo followed was thrown away unless the radar's frame ended within
    # 40 us of the bounds, and the same one was placed ten times over: 21 placements and 10 s for a burst.
    for read, tick, steps in ((1000, 7436, 9), (-8930, 12000, 11)):
      for seed in range(4):
        with self.subTest(read=read, seed=seed):
          configure()
          car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + tick, read=read, radar_jitter=800, seed=seed)
          cycles = self.measure(car)
          if read > 0:
            self.assertEqual((DONE, MEASURED, READ_BURST), (tel.cal_state, tel.cal_source, tel.read))
          else:
            self.assert_timed(read, within=400)
          self.assertLessEqual(tel.cal_steps, steps + 2)
          self.assertLess(cycles, 350)

  def test_every_stop_measures_again(self):
    # the read in use stays through the next stop's measurement, and a read that has moved is followed
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 12000, read=-8930)
    self.measure(car)
    self.assert_timed(-8930)
    self.assertEqual(1, tel.cal_runs)
    car.run(100)  # still at that stop: nothing more
    self.assertEqual((DONE, 1), (tel.cal_state, tel.cal_runs))
    self.assertEqual(0, self.race(car))
    self.assertEqual((NEEDED, MEASURED, READ_TIMED), (tel.cal_state, tel.cal_source, tel.read))
    car.read_due += 5000  # the PCM reads 5 ms later than it did
    car.drive(False)
    self.measure(car)
    self.assert_timed(-3930)
    self.assertEqual(2, tel.cal_runs)
    self.assertEqual(0, self.race(car))

  def test_stops_measured_in_one_drive_are_limited(self):
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 12000, read=-8930)
    for _ in range(8):
      self.measure(car)
      car.drive()
      car.run(20)
      car.drive(False)
    self.assertEqual((DONE, 6), (tel.cal_state, tel.cal_runs))
    sent = car.sent
    car.run(100)
    self.assertEqual(sent, car.sent)

  def test_no_echo_at_one_stop_is_tried_again_at_the_next(self):
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 12000, read=-8930, echo=False)
    self.measure(car, cycles=3000)
    self.assertEqual((FAILED, 1, 3, 1), (tel.cal_state, tel.cal_why, tel.cal_tries, tel.cal_runs))
    car.drive()
    car.run(100)
    car.drive(False)
    car.echo = True
    self.measure(car)
    self.assert_timed(-8930)

  def test_the_cars_we_have_captured(self):
    # tests/race_captures: what a real PCM's echo did under our requests (race_probe/capture.py writes them).
    # The simulated PCM has to show the same rhythm, and the measurement has to get that car's answer.
    kinds = {"burst": (READ_BURST, 1000), "timed": (READ_TIMED, -8930)}
    for path in sorted(glob.glob(os.path.join(os.path.dirname(__file__), "race_captures", "*.json"))):
      with self.subTest(capture=os.path.basename(path)):
        with open(path) as f:
          cap = json.load(f)
        runs = {int(k): v for k, v in cap["echo_runs"].items()}
        every = round(sum(k * v for k, v in runs.items()) / sum(runs.values()) * cap["frame_us"] / 1000) * 1000
        kind, read = kinds[cap["read"]]
        configure()
        car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 12000, read=read, echo_every=every)
        car.run(40 + 8 + 30)  # the schedules lock, then the rhythm: the echo follows ours
        seen, n = [], 1
        for a, b in zip(car.echo_log[-30:], car.echo_log[-29:], strict=False):
          if a == b:
            n += 1
          else:
            seen.append(n)
            n = 1
        seen = set(seen[1:])  # the first began before the window
        self.assertTrue(seen and seen <= set(runs) | {max(runs) + 1}, (seen, runs))
        self.measure(car)
        self.assertEqual((DONE, MEASURED, kind), (tel.cal_state, tel.cal_source, tel.read))

  def test_places_the_read_wherever_the_radar_is(self):
    # every read the PX2G can start with but the burst's, and two it cannot, against the radar's frame at
    # each part of the period. Right behind the radar's frame our frame cannot end ahead of the read, so the
    # read is only bounded to the gap between the two. (Just ahead of the radar's next frame ours is not put at
    # all: test_a_read_at_the_radars_frame_is_the_slots_read_there.)
    for read in (-3930, -8930, -13930, 6500, -500):
      for ahead in (150, 500, 1200, 5000, 12000, 18300):
        with self.subTest(read=read, ahead=ahead):
          configure()
          # the radar's frame ends `ahead` before the read
          tick = RADAR + RADAR_US + ahead - read
          car = Car(self, radar_phase=RADAR, beacon_phase=tick, read=read)
          cycles = self.measure(car)
          if (read, ahead) == (-500, 5000):
            # a first placement that ends 8 us before the read leaves only the burst to search: the burst's hold
            # covers a read this close ahead of the beacon, and the bounds still hold it
            self.assertEqual((DONE, MEASURED, READ_BURST), (tel.cal_state, tel.cal_source, tel.read))
            self.assertTrue(0 <= (sdiff(read % PERIOD, tel.cal_lo) + 40) % PERIOD <= tel.cal_width + 80)
          else:
            self.assert_timed(read, within=120 if ahead > 400 else 250)
          self.assertLess(cycles, 400)

  def test_a_read_at_the_radars_frame_is_the_slots_read_there(self):
    # the read within 1.5 ms before the radar's frame ends: ours is put neither side of it (it is not put where the
    # radar's next frame may start, nor can it be done sooner behind that frame). The echo follows ours everywhere
    # else, so the read is in that stretch, and the one of the slot's reads there is it.
    for read, ahead in ((-3930, 19700), (-8930, 19500), (-13930, 19200), (-3930, 18700)):
      with self.subTest(read=read, ahead=ahead):
        configure()
        car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + ahead - read, read=read)
        self.measure(car)
        self.assert_timed(read, within=150, seen=0)
        self.assertEqual((1 + READ_TIMED, 0), (tel.cal_answer, tel.cal_pending))
    # none of the slot's reads there (a read no PX2G can have, or a PCM with none): None, with the stretch, which is
    # held for like a read (below)
    for read, ahead in ((8500, 19700), (-7000, 19200)):
      with self.subTest(read=read, ahead=ahead):
        configure()
        car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + ahead - read, read=read)
        self.measure(car)
        self.assertEqual((DONE, MEASURED, READ_NONE, 0), (tel.cal_state, tel.cal_source, tel.read, tel.cal_seen))
        self.assertTrue(0 <= sdiff(read % PERIOD, tel.cal_lo) % PERIOD <= tel.cal_width)
        self.assertLess(tel.cal_width, 3000)

  def test_the_place_at_the_radars_frame_is_held_for(self):
    # the read inside the radar's own frame, and the bus has that frame end now ahead of it and now behind it:
    # held for the burst alone, one radar frame in ten was taken. One of the slot's reads is held for as that read,
    # any other as the stretch ours could not be put in
    for read, kind in ((-8930, READ_TIMED), (-6650, READ_NONE)):
      for seed in range(3):
        with self.subTest(read=read, seed=seed):
          configure()
          car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 200 - read, read=read, radar_jitter=600, seed=seed)
          self.measure(car, cycles=3000)
          self.assertEqual((DONE, kind), (tel.cal_state, tel.read))
          self.assertLess(abs(sdiff(tel.read_phase, read % PERIOD)), 1200 if kind == READ_NONE else 300)
          holds = tel.holds
          self.assertEqual(0, self.race(car, cycles=3000))
          self.assertGreater(tel.holds - holds, 1000)
    # handed over at the next start, it is held for from the first raced frame
    read = -8930
    configure()
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 200 - read, read=read, radar_jitter=600)
    lib.race_cal_seed(read % PERIOD, READ_NONE, 400)
    self.assertEqual((SEED, READ_NONE, read % PERIOD), (tel.cal_source, tel.read, tel.read_phase))
    car.unasked()
    self.assertEqual(0, self.race(car, cycles=3000))
    # and a None with no place (an older record) is the burst's hold, as it was
    configure()
    lib.race_cal_seed(0, READ_NONE, 0)
    self.assertEqual((READ_NONE, 0), (tel.read, tel.read_phase))

  def test_a_read_inside_the_burst_stays_the_beacons(self):
    # q = 19: the read is 1 ms after 0xFD is due, behind the burst, where our frame cannot be put
    for ahead in (300, 2500, 9000, 17000, 19500):
      with self.subTest(ahead=ahead):
        configure()
        car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + ahead)
        self.measure(car)
        self.assertEqual((DONE, MEASURED, READ_BURST), (tel.cal_state, tel.cal_source, tel.read))

  def test_a_pcm_that_checks_every_frame_has_no_read(self):
    # its echo follows ours wherever ours is put. With none of the slot's reads at the radar's frame that is None;
    # with one there it cannot be told from that read, nor with the radar's frame at the burst from the burst's,
    # and is held for as that, which costs a hold where one read would need it and nothing else. The next stop,
    # the radar's frame elsewhere, answers with another place: no read (test_answers_that_move_with_the_radar_are_no_read)
    for ahead, kind in ((6500, READ_NONE), (9000, READ_TIMED), (300, READ_BURST), (19500, READ_BURST)):
      with self.subTest(ahead=ahead):
        configure()
        car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + ahead, read=None)
        self.measure(car)
        self.assertEqual((DONE, MEASURED, kind, 0), (tel.cal_state, tel.cal_source, tel.read, tel.cal_seen))

  def denso(self, ahead, **kw):
    """A Denso PCM, its checks from 2.15 ms after 0xFD (where the tester's PX2H put them), the radar's frame
    starting `ahead` after 0xFD."""
    return Car(self, radar_phase=RADAR, beacon_phase=RADAR - ahead, read=2150, check_us=CHECK_US, **kw)

  def test_a_denso_answers_with_its_last_check_before_the_radars_next_frame(self):
    # it has no read: ours right behind the radar's frame wins everywhere. Sent late, ours is overwritten once it
    # shares a check with the radar's next frame, so the answer is that check and moves with the radar
    # (tester's PX2H-188K2-H, 2026-12-17: 7.1 ms, burst, 7.2, burst, 17.2, 13.1 over two drives)
    for ahead, check in ((5150, 2150), (10150, 7150), (15150, 12150), (150, 17150), (2500, None)):
      with self.subTest(ahead=ahead):
        configure()
        car = self.denso(ahead)
        self.measure(car)
        if check is None:
          self.assertEqual((DONE, MEASURED, READ_BURST), (tel.cal_state, tel.cal_source, tel.read))
        else:
          self.assert_timed(check, within=150)
        self.assertEqual(0, self.race(car))
    # a check within 1.4 ms of the radar's next frame is where ours is not put: the stretch there is the answer
    # (None, or the slot's read in it), and it moves with the radar all the same
    for ahead in (3500, 8500, 13500, 18500):
      with self.subTest(ahead=ahead):
        configure()
        car = self.denso(ahead)
        self.measure(car)
        self.assertEqual((DONE, MEASURED), (tel.cal_state, tel.cal_source))
        self.assertIn(tel.read, (READ_NONE, READ_TIMED))
        self.assertLess((ahead - tel.cal_lo) % PERIOD, 3000)   # the radar's frame starts in it
        self.assertEqual(0, self.race(car))

  def test_answers_that_move_with_the_radar_are_no_read(self):
    # the second stop's answer is another check: nothing is held for after that, and nothing is lost
    for first, drift in ((8500, 6000), (2500, 7000), (13500, 12000)):
      with self.subTest(first=first, drift=drift):
        configure()
        car = self.denso(first, radar_per=PERIOD - 2, radar_jitter=400, seed=first)
        self.measure(car)
        self.assertIn(tel.read, (READ_TIMED, READ_BURST, READ_NONE))
        car.drift(drift)
        self.measure(car)
        self.assertEqual((DONE, MEASURED, READ_EVERY, 0), (tel.cal_state, tel.cal_source, tel.read, tel.read_phase))
        holds = tel.holds
        stale = self.race(car, cycles=11000)  # over a full turn of the radar against the PCM
        self.assertEqual((0, 0, 0, 0), (stale, tel.holds - holds, tel.echo_stale, tel.read_moves))
        # and a later stop's answer, another check again, leaves it so
        car.drive(False)
        self.measure(car)
        self.assertEqual(READ_EVERY, tel.read)

  def test_a_pcm_held_for_on_a_change_is_never_taken_for_every(self):
    # fork: the same answers, on the PCM known to have a read (slot hold_on_change): Every would hold for none of its misses
    lib.safety_param_sp(16)
    try:
      for first, drift in ((8500, 6000), (2500, 7000), (13500, 12000)):
        with self.subTest(first=first, drift=drift):
          configure()
          car = self.denso(first, radar_per=PERIOD - 2, radar_jitter=400, seed=first)
          self.measure(car)
          car.drift(drift)
          self.measure(car)
          self.assertNotEqual(READ_EVERY, tel.read)
    finally:
      lib.safety_param_sp(0)

  def test_one_read_is_never_taken_for_none(self):
    # a PCM with one read gives the same answer wherever the radar's frame is, stop after stop
    for read, kind in ((1000, READ_BURST), (-3930, READ_TIMED), (-8930, READ_TIMED), (-13930, READ_TIMED)):
      for seed in range(2):
        with self.subTest(read=read, seed=seed):
          configure()
          car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 9000, read=read, radar_jitter=800, seed=seed)
          got = []
          for _ in range(6):
            self.measure(car)
            got.append(tel.read if tel.cal_state == DONE else None)
            car.drift(3300)
          # but where the read is in the radar's own frame, which cannot be looked at: no answer, or None
          self.assertTrue(set(got) <= {kind, READ_NONE, None} and got.count(kind) >= 4, got)

  def test_a_pcm_known_to_check_every_frame_is_not_held_for(self):
    # openpilot hands it over (the PCM's part, or an earlier drive): no hold from the first raced frame, and the
    # stop's answer, a check, does not bring one back
    car = self.denso(7500)
    lib.race_cal_seed(0, READ_EVERY, 0)
    self.assertEqual((SEED, READ_EVERY), (tel.cal_source, tel.read))
    self.measure(car)
    self.assertEqual((DONE, MEASURED, READ_EVERY), (tel.cal_state, tel.cal_source, tel.read))
    self.assertEqual(0, self.race(car))
    self.assertEqual(0, tel.holds)

  def test_a_pcm_wrongly_said_to_check_every_frame_gets_its_read_back(self):
    read = -3930
    # measured: a read the radar's next frame is nowhere near is a read
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100 - read, read=read)
    lib.race_cal_seed(0, READ_EVERY, 0)
    self.measure(car)
    self.assert_timed(read, within=250)
    self.assertEqual(0, self.race(car))
    # never measured: the race is lost, and the echo's backstop places the read
    configure()
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100 - read, read=read)
    lib.race_cal_seed(0, READ_EVERY, 0)
    car.unasked()
    car.drive()
    car.run(400)
    self.assertEqual((READ_TIMED, ECHO, 1), (tel.read, tel.cal_source, tel.read_moves))
    self.assertLess(abs(sdiff(tel.read_phase, read % PERIOD)), 300)
    car.stale = 0
    car.run(300)
    self.assertEqual(0, car.stale)
    # and no later answer makes it Every again under this mode
    car.drive(False)
    self.measure(car)
    self.assertEqual(READ_TIMED, tel.read)

  def test_a_measurements_late_frames_are_not_the_races_gap(self):
    # the last frame placed late is done after the measurement ends (tester's PX2H: an 18 ms gap, nothing raced)
    for make in (lambda: self.denso(8500), lambda: Car(self, radar_phase=RADAR, beacon_phase=RADAR + 9000, read=-3930)):
      configure()
      car = make()
      self.measure(car)
      car.run(20)
      self.assertEqual(0, tel.gap_max)
      # nor at the later stops, where the last placement's frame fires after the answer is in
      for _ in range(3):
        self.race(car, cycles=1500)
        car.drive(False)
        self.measure(car)
        car.run(20)
        self.assertTrue(0 < tel.gap_max < 1000, tel.gap_max)

  def near_the_radars_frame(self, jitter, per):
    """A read from 0.9 ms ahead of the radar's frame to 1.4 ms behind its start: (right, no answer, wrong)."""
    read, got = -8930, [0, 0, 0]
    for x in range(-900, 1500, 100):
      for seed in range(2 if jitter else 1):  # the seed is the jitter's
        configure()
        car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + x - read, read=read, radar_per=per, radar_jitter=jitter, seed=seed)
        self.measure(car, cycles=3000)
        off = abs(sdiff(tel.read_phase, read % PERIOD))
        answered = tel.cal_state == DONE and tel.read in (READ_TIMED, READ_BURST)
        got[0 if answered and tel.read == READ_TIMED and off <= 600 else 2 if answered else 1] += 1
    return got

  def test_a_read_the_radars_frame_drifts_across_is_not_placed_elsewhere(self):
    # the radar 2 us a cycle fast or slow, or neither: a read just ahead of its frame is behind it before the
    # measurement is over, and the echo then stands still wherever ours is put. That came out as a read at the
    # end of the burst, 9 ms off (1 of these with the radar fast)
    for per in (PERIOD - 2, PERIOD, PERIOD + 2):
      with self.subTest(per=per):
        right, _, wrong = self.near_the_radars_frame(0, per)
        self.assertEqual(0, wrong)
        self.assertGreater(right, 5)

  def test_a_read_inside_the_radars_jitter_is_rarely_placed_elsewhere(self):
    # the bus has the radar's frame end now ahead of the read and now behind it: no placement of ours can find
    # it. More of these now end without an answer: 3 of the 144 give a wrong one, where 9 did
    wrong = sum(self.near_the_radars_frame(600, per)[2] for per in (PERIOD - 2, PERIOD, PERIOD + 2))
    self.assertLessEqual(wrong, 3)

  def test_ours_is_never_pending_as_the_radars_next_frame_starts(self):
    # Two senders of one ID start together on a busy bus and differ in their data: a bit error, both sent again
    # together, sixteen times over, until the panda is error passive. The owner's drive 00000200: bit1Error +17,
    # +14, +5, +1, +4 with the transmit error count at 127 in the first measurement and +17 in the third; a
    # tester's PYKB 17 to 22 bus errors a measurement with no hold sent.
    # It took a read up to 3 ms behind the radar's frame, which ours is placed at the top of the period for, and
    # a bus that keeps the radar's frame back (here as a PW67's does: 0.25 / 0.98 / 1.86 ms at p50 / p90 / p99):
    # the drop was armed for a time already past, which the timer then did not match (late_timers), allowed nothing
    # for the radar starting ahead of its earliest start so far, and stopped guarding once the measurement ended.
    # Before: 9 of these 18 sent a frame of ours behind the radar's next one (its counter the one before, which
    # Car's own check stops at), or had it pending as that frame started.
    read = -9016
    for behind in range(-1000, 3500, 500):
      for seed in range(2):
        with self.subTest(behind=behind, seed=seed):
          configure()
          car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + behind - read, read=read, radar_per=PERIOD - 1, seed=seed, blocks=BUSY)
          self.measure(car, cycles=3000)
          car.run(50)   # and a frame of ours left over from the measurement
          self.assertEqual((0, 0), (car.meets, car.late_timers))
          if tel.cal_state == DONE:
            self.assert_read_in_use(read, within=300)

  def test_the_radar_drifting_does_not_move_the_answer(self):
    # 5 us a cycle, three times what the cars drift: the read is placed in the PCM's time
    for per in (PERIOD - 5, PERIOD + 5):
      with self.subTest(per=per):
        configure()
        car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 9000, read=-3930, radar_per=per)
        self.measure(car)
        self.assert_timed(-3930, within=200)

  def test_a_slow_echo_and_requests_off_the_radars_beat(self):
    # the echo six cycles behind, and openpilot's requests on their own clock: a radar frame now and
    # then sees the same request twice
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 12000, read=-8930, echo_lag=6, op_per=PERIOD + 300)
    self.measure(car)
    self.assert_timed(-8930)
    self.assertIn(tel.cal_lag, (11, 12, 13))

  def test_no_echo_gives_up(self):
    # a PCM whose CRZ_EVENTS does not follow CRZ_INFO with the cruise off: nothing to measure by
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 9000, read=-3930, echo=False)
    self.measure(car, cycles=3000)
    self.assertEqual((FAILED, READ_BURST), (tel.cal_state, tel.read))

  def test_a_stop_given_up_on_says_how_far_it_got(self):
    # the fleet's failed measurements carried the bounds of the answer before (10 of 115 reports, 8 unresolved): what
    # this stop bounded the read to is what says why
    read = -8930
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 12000, read=read)
    self.measure(car)
    self.assert_timed(read)
    self.assertLess(tel.cal_width, 200)
    car.drive()
    car.run(60)
    car.drive(False)
    car.echo = False   # the echo follows nothing at this stop
    self.measure(car, cycles=3000)
    self.assertEqual((FAILED, 0, 0), (tel.cal_state, tel.cal_answer, tel.cal_pending))
    self.assertEqual(PERIOD, tel.cal_width)  # nothing bounded: the whole period, not the last answer's 0.1 ms
    self.assert_read_in_use(read)

  def assert_read_in_use(self, read, within=200):
    self.assertEqual(READ_TIMED, tel.read)
    self.assertLess(abs(sdiff(tel.read_phase, read % PERIOD)), within)

  def test_nothing_is_sent_once_measured(self):
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 9000, read=-3930)
    self.measure(car)
    sent, holds = car.sent, car.holds
    car.run(200)  # openpilot still asking
    self.assertEqual((sent, holds), (car.sent, car.holds))

  def test_nothing_is_sent_without_openpilots_request(self):
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 9000, read=-3930)
    car.asking = False
    car.run(400)
    self.assertEqual((0, 0), (car.sent, car.holds))
    self.assertIn(tel.cal_state, (NEEDED, SWEEP))
    car.asking = True
    self.measure(car)
    self.assert_timed(-3930)

  def test_the_cruise_coming_on_ends_the_measurement(self):
    # the driver sets the cruise mid-measurement: from the radar's first active frame ours follows it at once
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 9000, read=-3930)
    car.run(160)
    self.assertEqual(SWEEP, tel.cal_state)
    car.drive()
    car.run(3)
    n = len(car.ours_end)
    car.run(100)
    self.assertEqual(NEEDED, tel.cal_state)
    self.assertEqual(100, len(car.ours_end) - n)
    self.assertLess(max(after for _, after in car.ours_end[n:]), 600)
    car.drive(False)
    self.measure(car)
    self.assert_timed(-3930)

  def test_our_late_frame_never_meets_the_radars_next(self):
    # other senders' frames fill 2.5 ms behind each radar frame, so a frame of ours aimed late in the
    # period can still be waiting as the radar's next comes due: it is dropped first
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 21000 - 800, read=-600, train_us=2500)
    self.measure(car, cycles=4000)
    self.assertEqual(0, car.meets)
    self.assertIn(tel.cal_state, (DONE, FAILED))

  def test_the_race_holds_for_the_measured_read(self):
    # q = 4 with the radar's frame ending 100 us before the read: unheld, every read finds the radar's frame.
    # Measured while stopped, the first raced cycle is already held. Likewise off the slot's reads, where the
    # SHBT-188K2-F read on two drives (6.7 and 13.8 ms after 0xFD)
    for read in (-3930, 6710 - PERIOD, 13837 - PERIOD):
      with self.subTest(read=read):
        configure()
        car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100 - read, read=read)
        self.measure(car)
        self.assert_timed(read, within=250)  # right behind the radar's frame: bounded to the gap between it and ours
        holds = tel.holds
        self.assertEqual(0, self.race(car))
        self.assertGreater(tel.holds - holds, 500)
        self.assertEqual(0, tel.read_moves)

  def test_unmeasured_that_race_is_lost_until_the_echo_places_the_read(self):
    # the same car with nothing measured (openpilot never asked): the backstop finds the read from the lost race
    read = -3930
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100 - read, read=read)
    car.unasked()
    car.drive()
    car.run(400)
    self.assertGreater(car.stale, 5)
    self.assertEqual((READ_TIMED, ECHO, 1), (tel.read, tel.cal_source, tel.read_moves))

  def test_a_seeded_read_times_the_race_before_anything_is_measured(self):
    # an earlier drive's read, handed over with the safety mode; this drive starts already moving
    read = -3930
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100 - read, read=read)
    lib.race_cal_seed(read % PERIOD, READ_TIMED, 0)
    self.assertEqual((SEED, READ_TIMED, read % PERIOD), (tel.cal_source, tel.read, tel.read_phase))
    car.asking = False
    car.run(150)
    self.assertEqual(0, car.sent)  # openpilot not asking: nothing measured, nothing sent
    car.asking = True
    self.assertEqual(0, self.race(car))
    self.assertEqual((0, SEED), (tel.read_moves, tel.cal_source))

  def test_a_seeded_read_is_still_measured(self):
    # the PCM may place its read anew at power-up: the seed is where the hold starts, not the answer
    read = -3930
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 9000, read=read)
    lib.race_cal_seed(read % PERIOD, READ_TIMED, 0)
    car.run(2)
    self.assertEqual((NEEDED, SEED), (tel.cal_state, tel.cal_source))
    self.measure(car)
    self.assert_timed(read)

  def test_a_wrong_seed_is_put_right_at_the_first_stop(self):
    # the PCM powered up with another read than the one kept from an earlier drive
    read = -3930
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100 - read, read=read)
    lib.race_cal_seed(-8930 % PERIOD, READ_TIMED, 0)
    self.measure(car)
    self.assert_timed(read, within=250)
    self.assertEqual(0, self.race(car))
    self.assertEqual(0, tel.read_moves)

  def test_a_wrong_seed_never_measured_is_moved_by_the_race(self):
    read = -3930
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100 - read, read=read)
    lib.race_cal_seed(-8930 % PERIOD, READ_TIMED, 0)
    car.unasked()
    car.drive()
    car.run(400)
    self.assertEqual((READ_TIMED, ECHO, 1), (tel.read, tel.cal_source, tel.read_moves))
    self.assertLess(abs(sdiff(tel.read_phase, read % PERIOD)), 300)

  def test_a_seed_kept_when_the_measurement_gives_up(self):
    # the echo does not follow with the cruise off: the handed-over read stays in use
    read = -3930
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 9000, read=read, echo=False)
    lib.race_cal_seed(read % PERIOD, READ_TIMED, 0)
    self.measure(car, cycles=3000)
    self.assertEqual((FAILED, SEED, READ_TIMED, read % PERIOD), (tel.cal_state, tel.cal_source, tel.read, tel.read_phase))

  def test_a_measurement_the_car_keeps_cutting_short_is_not_given_up(self):
    # stop-and-go: the car rolls again before each measurement ends
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 9000, read=-3930)
    car.run(110)
    for _ in range(6):
      car.drive(False)
      car.run(40)
      self.assertEqual(SWEEP, tel.cal_state)
      car.drive()
      car.run(20)
      self.assertEqual(NEEDED, tel.cal_state)
    car.drive(False)
    self.measure(car)
    self.assert_timed(-3930)

  # ---- which answers move the hold (race_cal_give)

  def ten_ms(self, ahead, **kw):
    """A PCM that checks every 10 ms, 5.9 and 15.9 ms after 0xFD (the answers of a tester's SH32-188K2-B, 2026-12-18),
    the radar's frame starting `ahead` after 0xFD."""
    return Car(self, radar_phase=RADAR, beacon_phase=RADAR - ahead, read=5900, check_us=10000, **kw)

  def test_every_stays_every_wherever_the_radars_frame_is(self):
    # a check's answer is up to the checks' period ahead of the radar's next frame. With checks 10 ms apart that is
    # further than a 5 ms check's, and a PCM handed over as Every went back to a timed hold at 5 of these 13 places
    # (the tester's SH32: Every, then timed 16125 with the radar's frame 6.8 ms on, and 825 holds in 1,668 cycles)
    for ahead in range(500, 20000, 1500):
      with self.subTest(ahead=ahead):
        configure()
        car = self.ten_ms(ahead)
        lib.race_cal_seed(0, READ_EVERY, 0)
        self.measure(car)
        self.assertEqual((DONE, READ_EVERY), (tel.cal_state, tel.read))
        self.assertEqual(0, self.race(car))
        self.assertEqual(0, tel.holds)

  def test_no_read_found_under_every_brings_no_hold_back(self):
    # the echo followed ours wherever ours could be put: what a PCM that checks every frame does. That answer
    # (None, with the radar's own frame as the place not looked at) put a hold there: 3,210 over a turn of the radar
    car = self.denso(7500, radar_per=PERIOD - 2)
    lib.race_cal_seed(0, READ_EVERY, 0)
    self.measure(car)
    self.assertEqual((DONE, READ_EVERY), (tel.cal_state, tel.read))
    stale = self.race(car, cycles=11000)
    self.assertEqual((0, 0, 0), (stale, tel.holds, tel.hold_cut))

  def test_a_hold_that_never_ran_is_not_counted_as_cut(self):
    # the radar's frame due where the burst's hold would be longer than a hold may be: counted for every cycle,
    # under Every too, where no hold runs (tester's PX2D: 1,034 cut, 0 holds)
    for kind, held in ((READ_EVERY, False), (READ_BURST, True)):
      with self.subTest(kind=kind):
        configure()
        car = self.denso(16600, radar_jitter=600)
        lib.race_cal_seed(0, kind, 0)
        car.unasked()
        car.drive()
        car.run(600)
        self.assertEqual(held, tel.holds > 500)
        self.assertLessEqual(tel.hold_cut, tel.holds)
        self.assertEqual(held, tel.hold_cut > 500)

  def test_the_read_at_the_radars_jittering_frame_is_answered_right(self):
    # the read where the bus has the radar's frame end now ahead of it and now behind: three placings that answered
    # wrong, 1 to 8 ms off, the bounds taken to end at the last place ours fitted. With the right read handed over,
    # the wrong answer was the hold's from then on, and with the next stop's right one the PCM was taken to check
    # every frame: no hold. (The owner's PX2G, drive 00000200: read at 11.0 ms, answers 9135 and 8896 with the
    # radar's frame there.) The stretch ours cannot be put in holds one of the slot's reads: that is the answer
    read = -8930
    for per, x, seed in ((PERIOD - 2, 200, 0), (PERIOD, 600, 1), (PERIOD, 800, 1)):
      for seeded in (True, False):
        with self.subTest(per=per, x=x, seed=seed, seeded=seeded):
          configure()
          car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + x - read, read=read, radar_per=per, radar_jitter=600, seed=seed)
          if seeded:
            lib.race_cal_seed(read % PERIOD, READ_TIMED, 0)
          for stop in range(3):
            self.measure(car, cycles=3000)
            self.assertEqual((DONE, MEASURED, READ_TIMED), (tel.cal_state, tel.cal_source, tel.read), stop)
            self.assertLess(abs(sdiff(tel.read_phase, read % PERIOD)), 300, stop)
            self.assertEqual((READ_TIMED + 1, 0), (tel.cal_answer, tel.cal_pending), stop)
            car.drift(4000)

  def test_one_answer_off_the_slots_reads_moves_no_hold(self):
    # an answer that is on none of the slot's reads and not the read in use is one answer: reported, and the hold
    # stays where it is. Here a PCM that reads where the slot knows of no read, measured once
    read, used = -6500, -8930 % PERIOD
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 9000, read=read)
    lib.race_cal_seed(used, READ_TIMED, 0)
    self.measure(car)
    self.assertEqual((DONE, SEED, READ_TIMED, used), (tel.cal_state, tel.cal_source, tel.read, tel.read_phase))
    self.assertEqual((READ_TIMED + 1, 1), (tel.cal_answer, tel.cal_pending))
    self.assertTrue(tel.cal_lo - 40 <= read % PERIOD <= tel.cal_lo + tel.cal_width + 40)

  def test_a_read_on_none_of_the_slots_is_followed_once_two_stops_agree(self):
    # a PCM whose read is where the slot knows of none, 13.5 ms after 0xFD, and another read handed over
    read = -6500
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 9000, read=read)
    lib.race_cal_seed(-3930 % PERIOD, READ_TIMED, 0)
    self.measure(car)
    self.assertEqual((DONE, SEED, READ_TIMED, -3930 % PERIOD, 1), (tel.cal_state, tel.cal_source, tel.read, tel.read_phase, tel.cal_pending))
    self.assertTrue(tel.cal_lo - 40 <= read % PERIOD <= tel.cal_lo + tel.cal_width + 40)  # the answer itself is reported
    car.drift(5000)
    self.measure(car)
    self.assert_timed(read)
    self.assertEqual(0, tel.cal_pending)
    self.assertEqual(0, self.race(car))
    # with nothing handed over the first answer is the hold's at once: a part that reads anew at every power-up is
    # handed nothing (openpilot race_read.py FRESH_PCMS; the SHBT-188K2-F, 6.7 ms after 0xFD on one drive)
    for read in (-6500, 6710 - PERIOD):
      with self.subTest(read=read):
        configure()
        car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 9000, read=read)
        self.measure(car)
        self.assert_timed(read)
        self.assertEqual(0, tel.cal_pending)
        self.assertEqual(0, self.race(car))

  def test_a_read_placed_anew_on_one_of_the_slots_is_followed_at_once(self):
    # the owner's PX2G-188K2-H, drives 000001ff and 00000200: the burst's read on every drive before, 9 ms before
    # 0xFD on these two, the burst's again after. Each change is the hold's at the first stop
    for was, read, kind in (((0, READ_BURST), -8930, READ_TIMED), ((-8930 % PERIOD, READ_TIMED), 1000, READ_BURST),
                            ((-3930 % PERIOD, READ_TIMED), -13930, READ_TIMED)):
      with self.subTest(read=read):
        configure()
        car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 12000, read=read)
        lib.race_cal_seed(*was, 0)
        self.measure(car)
        self.assertEqual((DONE, MEASURED, kind, 0), (tel.cal_state, tel.cal_source, tel.read, tel.cal_pending))
        if kind == READ_TIMED:
          self.assert_timed(read)
        self.assertEqual(0, self.race(car))

  # The tester's SHBT-188K2-F reads 13.8 ms after 0xFD, on none of the slot's reads. With the radar's frame this long ahead
  # of 0xFD at a stop and drifting 1 us a cycle, its next one comes where ours would have to go to bound that read: the
  # bounds stay too wide, the slot's read 2.2 ms on is in them, and that is the answer
  SHBT_READ, SHBT_GUESS_AT, SLOT_READ = -6200, 4800, 15984

  def park(self, car, ahead):
    """The next stop, the radar's frame this long ahead of 0xFD as it is measured."""
    car.drift(round(car.tick - car.radar_due - ahead) % PERIOD + 120)

  def assert_guess(self, pending):
    self.assertEqual((DONE, READ_TIMED + 1, self.SLOT_READ - 300, 600, pending),
                     (tel.cal_state, tel.cal_answer, tel.cal_lo, tel.cal_width, tel.cal_pending))

  def test_a_guess_never_moves_the_hold_off_a_read_that_was_bounded(self):
    # drives 000000b7, ba and bc: the read measured right, then the guess, and the race lost to the radar
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 9000, read=self.SHBT_READ, beacon_per=PERIOD + 1)
    self.measure(car)
    self.assert_timed(self.SHBT_READ, within=250)
    bounded = tel.read_phase
    for stop in range(2):  # nor do two of them: each is the slot's read by its own making
      self.park(car, self.SHBT_GUESS_AT)
      self.measure(car)
      self.assert_guess(pending=1)
      self.assertEqual((MEASURED, READ_TIMED, bounded), (tel.cal_source, tel.read, tel.read_phase), stop)
    for ahead in range(0, PERIOD, 2000):  # and the race is held for the read, wherever the radar's frame is
      self.park(car, ahead)
      self.assertEqual(0, self.race(car, 200), ahead)

  def test_the_first_bounded_read_replaces_a_guess(self):
    # drive 000000b7: the first stop, with nothing handed over, gave the guess, and the second's answer waited for a third
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + self.SHBT_GUESS_AT, read=self.SHBT_READ, beacon_per=PERIOD + 1)
    self.measure(car)
    self.assert_guess(pending=0)
    self.assertEqual((MEASURED, self.SLOT_READ), (tel.cal_source, tel.read_phase))
    self.park(car, 9000)
    self.measure(car)
    self.assert_timed(self.SHBT_READ, within=250)
    self.assertEqual(0, tel.cal_pending)

  def test_a_guess_the_read_handed_over_agrees_with_outlasts_one_answer(self):
    # a read the fleet's cars of that part have, handed over, and a guess at the same: one bounded answer elsewhere is one
    # answer still. (The PCM's read is moved under it here to have one: no part is known to do that within a drive.)
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 3000, read=self.SLOT_READ - PERIOD, beacon_per=PERIOD + 1)
    lib.race_cal_seed(self.SLOT_READ, READ_TIMED, 300)
    self.measure(car)
    self.assert_guess(pending=0)
    car.read_due += self.SHBT_READ - (self.SLOT_READ - PERIOD)
    self.park(car, 9000)
    self.measure(car)
    self.assertEqual((DONE, 1, self.SLOT_READ), (tel.cal_state, tel.cal_pending, tel.read_phase))

  def test_a_guess_still_moves_the_hold_off_a_read_handed_over(self):
    # a tester's PW67-188K2-E reads at 6.2 or 16.2 ms, one or the other per power-up: on drives 000002e7 and 000002e9 the
    # last drive's read was handed over and a guess put the hold right, a stop ahead of the measurement that bounded it
    car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 3000, read=16200 - PERIOD, beacon_per=PERIOD + 1)
    lib.race_cal_seed(6251, READ_TIMED, 100)
    self.measure(car)
    self.assert_guess(pending=0)
    self.assertEqual((MEASURED, self.SLOT_READ), (tel.cal_source, tel.read_phase))
    self.assertEqual(0, self.race(car))

  def test_how_long_after_the_radars_frame_ours_ends_is_counted_unheld(self):
    # what hold_gap_us has to cover on a car: other senders' frames with lower IDs behind the radar's frame, ours after them
    for train, over in ((0, (0, 0, 0)), (1200, (1, 0, 0)), (1900, (1, 1, 0)), (3200, (1, 1, 1))):
      with self.subTest(train=train):
        test_race.configure(RADAR_RACE)
        bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + 9000, train_us=train)  # the radar's frame far from 0xFD: no hold
        for n in range(300):
          self.assertEqual(1, bus.cycle(n))
        self.assertEqual((0, 300), (tel.holds, tel.gap_free))
        self.assertEqual(tuple(300 * x for x in over), (tel.gap_1ms, tel.gap_2ms, tel.gap_over))
    # a cycle whose radar frame a hold kept back is not one: its gap is the burst's
    test_race.configure(RADAR_RACE)
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 1700, train_us=1700)
    for n in range(700):
      self.assertEqual(1, bus.cycle(n))
    self.assertGreater(tel.holds, 600)
    self.assertEqual(700 - len(bus.held), tel.gap_free)

  def test_a_seed_is_refused_out_of_range_or_without_the_race(self):
    lib.race_cal_seed(PERIOD, READ_TIMED, 0)
    lib.race_cal_seed(100, 4, 0)
    self.assertEqual((0, READ_BURST), (tel.cal_source, tel.read))
    self.assertEqual(0, lib.set_safety_hooks(CarParams.SafetyModel.mazda, 0))
    lib.race_test_reset()
    lib.race_cal_seed(100, READ_TIMED, 0)
    self.assertEqual((0, 0), (tel.cal_state, tel.read))


if __name__ == "__main__":
  unittest.main()
