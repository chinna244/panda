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
                                   RADAR, RADAR_US, RADAR_RACE, crz_info, hold_buf, hw_log, hw_log_n, hw_pending, lib, ramp, sdiff, tel,
                                   timer, timer_armed, timer_at)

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
  openpilot commands (stale), and frames of ours pending as the radar's next came due (meets: two senders of one ID)."""

  def __init__(self, test, radar_phase, beacon_phase, read=1000, radar_per=PERIOD, beacon_per=PERIOD, op_per=PERIOD,
               echo_lag=3, burst_us=BURST_US, echo=True, train_us=0, echo_every=ECHO_EVERY, radar_jitter=0, seed=0, check_us=0):
    self.test = test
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
      for i in (0, 1):
        if timer_armed[i]:
          ev.append((max(self.now, self.now + sdiff(timer_at[i], int(self.now) & 0xFFFFFFFF)), 5 + i, ("timer", i)))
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

  def assert_timed(self, read, within=120):
    self.assertEqual((DONE, MEASURED, READ_TIMED, 1), (tel.cal_state, tel.cal_source, tel.read, tel.cal_seen))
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
    # read is only bounded to the gap between the two.
    for read in (-3930, -8930, -13930, 6500, -500):
      for ahead in (150, 500, 1200, 5000, 12000, 18300, 19200):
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

  def test_a_read_inside_the_radars_own_frame_cannot_be_told_from_none(self):
    # the read within 0.6 ms before the radar's frame ends: ours can be put neither side of it. The answer is None,
    # with the place it could not look, which openpilot takes only from two measurements with no place in common.
    for read, ahead in ((-3930, 19700), (6500, 19700), (-8930, 19500)):
      with self.subTest(read=read, ahead=ahead):
        configure()
        car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + ahead - read, read=read)
        self.measure(car)
        self.assertEqual((DONE, MEASURED, READ_NONE, 0), (tel.cal_state, tel.cal_source, tel.read, tel.cal_seen))
        self.assertTrue(0 <= sdiff(read % PERIOD, tel.cal_lo) % PERIOD <= tel.cal_width)
        self.assertLess(tel.cal_width, 900)

  def test_the_place_none_could_not_look_at_is_held_for(self):
    # the read inside the radar's own frame, and the bus has that frame end now ahead of it and now behind it:
    # held for the burst alone, one radar frame in ten was taken
    read = -8930
    for seed in range(3):
      with self.subTest(seed=seed):
        configure()
        car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + 200 - read, read=read, radar_jitter=600, seed=seed)
        self.measure(car, cycles=3000)
        self.assertEqual((DONE, READ_NONE), (tel.cal_state, tel.read))
        self.assertLess(abs(sdiff(tel.read_phase, read % PERIOD)), 500)
        holds = tel.holds
        self.assertEqual(0, self.race(car, cycles=3000))
        self.assertGreater(tel.holds - holds, 1000)
    # handed over at the next start, it is held for from the first raced frame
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
    for ahead in (300, 9000, 19500):
      with self.subTest(ahead=ahead):
        configure()
        car = Car(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + ahead, read=None)
        self.measure(car)
        # with the radar's frame right behind the burst the one place left is the burst's: the same hold either way
        self.assertEqual((DONE, MEASURED, READ_BURST if ahead == 19500 else READ_NONE, 0),
                         (tel.cal_state, tel.cal_source, tel.read, tel.cal_seen))

  def denso(self, ahead, **kw):
    """A Denso PCM, its checks from 2.15 ms after 0xFD (where the tester's PX2H put them), the radar's frame
    starting `ahead` after 0xFD."""
    return Car(self, radar_phase=RADAR, beacon_phase=RADAR - ahead, read=2150, check_us=CHECK_US, **kw)

  def test_a_denso_answers_with_its_last_check_before_the_radars_next_frame(self):
    # it has no read: ours right behind the radar's frame wins everywhere. Sent late, ours is overwritten once it
    # shares a check with the radar's next frame, so the answer is that check and moves with the radar
    # (tester's PX2H-188K2-H, 2026-12-17: 7.1 ms, burst, 7.2, burst, 17.2, 13.1 over two drives)
    for ahead, check in ((3500, 2150), (8500, 7150), (13500, 12150), (18500, 17150), (2500, None)):
      with self.subTest(ahead=ahead):
        configure()
        car = self.denso(ahead)
        self.measure(car)
        if check is None:
          self.assertEqual((DONE, MEASURED, READ_BURST), (tel.cal_state, tel.cal_source, tel.read))
        else:
          self.assert_timed(check, within=150)
        self.assertEqual(0, self.race(car))

  def test_answers_that_move_with_the_radar_are_no_read(self):
    # the second stop's answer is another check: nothing is held for after that, and nothing is lost
    for first, drift in ((8500, 6000), (2500, 7000), (13500, 12000)):
      with self.subTest(first=first, drift=drift):
        configure()
        car = self.denso(first, radar_per=PERIOD - 2, radar_jitter=400, seed=first)
        self.measure(car)
        self.assertIn(tel.read, (READ_TIMED, READ_BURST))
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
    # Measured while stopped, the first raced cycle is already held.
    read = -3930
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
