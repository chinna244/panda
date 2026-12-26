"""
fork: holds only for a command the PCM may not have (board/drivers/race_bus_hold.h, slot hold_on_change; opendbc
MAZDA_PARAM_SP_RACE_HOLD_ON_CHANGE), on the PW67's own timing (tests/race_pcms). That PCM ignores a frame that repeats the last
counter, so a read of the radar's frame leaves it on openpilot's last command. It reads at one of two places, 10 ms apart, by
how it powered up. So whichever it is and whichever is stored, it is never left far from openpilot's command, and with a steady
command the radar's frame is hardly ever kept back.
"""
import random
import unittest

from opendbc.car.mazda.mazdacan import crz_info_checksum
from panda.tests import test_race
from panda.tests.test_race import (CRZ_EVENTS, PERIOD, RADAR, RADAR_RACE, RADAR_US, READ_Q4_US, Bus, Feedback, configure, lib, ramp, sdiff,
                                   tel)
from panda.tests.test_race_pcms import FIXTURES, TestRacePcms as _Pcms, load as load_pcm

HOLD_ON_CHANGE = 16
TIMED, EVERY = 1, 3
PW67 = next(p for p in FIXTURES if "pw67" in p)
READS = (5984, 6226, 6556, 16288, 16422, 16556)  # measured on it (route 00000076's as its bounds), and 6556 to match
NEAR = 90    # 0.05 m/s2, and an echo step on it, in 1/1024
WARM = 160   # cycles: the trackers lock after about 100


class TwoReads(Bus):
  """A PCM that takes a value only at the second good read in a row (route 00000076 t+138.7 left that open)."""
  def cycle(self, n, **kw):
    before = self.taken
    sent = super().cycle(n, **kw)
    if self.stale and self.stale[-1] >= n - 1:
      self.taken = self.echoes[-1] = before
    return sent


class ThreeReads(Bus):
  def cycle(self, n, **kw):
    before = self.taken
    sent = super().cycle(n, **kw)
    if self.stale and self.stale[-1] >= n - 2:
      self.taken = self.echoes[-1] = before
    return sent


def at(read):
  return read - PERIOD if read > PERIOD // 2 else read


def steady(n):
  return 4096 + 200


def cruise(n):
  # a set speed held: +-0.12 m/s2 over 6 s
  return 4096 + round(123 * abs(((n / 150) % 2) - 1) * 2 - 123)


def brake(start, jerk=5.0, to=-3.5):
  """Steady, then braking at jerk m/s3."""
  return lambda n: 4096 + round(1024 * max(to, 0.2 - max(0, n - start) * 0.02 * jerk))


class TestHoldOnChange(unittest.TestCase):
  def setUp(self):
    lib.safety_param_sp(HOLD_ON_CHANGE)

  def tearDown(self):
    lib.safety_param_sp(0)

  def drive(self, read, seed, lead, cmd, cycles=700, cls=Bus, drift=0.0, late=0, half=128, rng=0, **kw):
    """(cycles in a row the PCM is off openpilot's command, worst; holds a second), the radar's frame lead us ahead of the read."""
    r = random.Random(rng)
    configure(RADAR_RACE)
    lib.race_cal_seed(seed % PERIOD, TIMED, half)
    bus = cls(self, radar_phase=RADAR, beacon_phase=RADAR + lead - at(read), radar_per=PERIOD + drift, read_us=at(read),
              radar_late=lambda n: r.randint(0, late), keep_us=4000, **kw)
    off = worst = holds = 0
    sent = []
    for n in range(cycles):
      if n == WARM:
        holds = tel.holds
      self.assertEqual(1, bus.cycle(n, op_accel_raw=cmd(n)))
      sent = [*sent[-1:], bus.ours_raw]
      off = off + 1 if min(abs(s - bus.taken) for s in sent) > NEAR else 0
      if n >= WARM:
        worst = max(worst, off)
    return worst, (tel.holds - holds) / (cycles - WARM) * 50

  def test_a_brake_frame_in_the_way_costs_one_more_cycle(self):
    # the DSC's 0x21E due just ahead of the read and 1.6 ms of other frames behind the radar's: the hold that waited for the one
    # lost the read to the other, and the next does not wait
    for read in READS:
      for dsc in range(-2400, 1, 200):
        with self.subTest(read=read, dsc=dsc):
          worst, _ = self.drive(read, 16422, 350, brake(300), cycles=360, train_us=1600, dsc_us=(at(read) + dsc))
          self.assertLessEqual(worst, 3)

  def test_a_steady_command_leaves_the_radar_alone(self):
    for read in READS:
      for lead in (0, 250, 400, 800, 1500, 3000):
        with self.subTest(read=read, lead=lead):
          worst, rate = self.drive(read, 16422, lead, steady)
          self.assertEqual(0, worst)
          self.assertLess(rate, 0.5)

  def test_a_cruise_is_held_for_a_few_times_a_second(self):
    for read in READS:
      worst, rate = self.drive(read, 16422, 350, cruise, cycles=1500)
      self.assertLessEqual(worst, 1)
      self.assertLess(rate, 10)

  def test_braking_reaches_the_pcm(self):
    # at any moment, with either read stored, for a PCM that takes the first good read and one that needs two
    for cls, most in ((Bus, 1), (TwoReads, 2)):
      for read in READS:
        for seed in (5984, 6226, 16422):
          for lead in (240, 300, 500, 700):
            with self.subTest(cls=cls.__name__, read=read, seed=seed, lead=lead):
              worst, _ = self.drive(read, seed, lead, brake(300 + lead % 7), cycles=420, cls=cls)
              self.assertLessEqual(worst, most)

  def test_any_phase_drift_and_jitter(self):
    rng = random.Random(3)
    for k in range(120):
      read, seed, lead = rng.choice(READS), rng.choice((5984, 6226, 16422)), rng.randint(-1500, 3500)
      drift, late, train = rng.uniform(-3, 3), rng.choice((0, 200, 600)), rng.choice((0, 0, 700))
      with self.subTest(k=k, read=read, seed=seed, lead=lead, drift=drift, late=late, train=train):
        worst, _ = self.drive(read, seed, lead, ramp, drift=drift, late=late, rng=k, train_us=train)
        self.assertLessEqual(worst, 2)

  def test_the_pcms_frame_is_never_held_back(self):
    fx = load_pcm(PW67)
    for read in (5984, 6226, 16422):
      with self.subTest(read=read):
        _, results = _Pcms().run_sweep(fx, "timed", read)
        self.assertLessEqual(sum(r["delayed"][CRZ_EVENTS] for r in results), 2)

  def test_the_feedback_guard_is_as_it_was(self):
    # a hold may starve the angle EPS's feedback no more than with a hold every cycle: also while the echo is lost
    skips = 0
    for seed_off, load in ((0, (450, 16)), (1200, (450, 16)), (0, (400, 20)), (1200, (400, 20))):
      gaps = []
      for param in (0, HOLD_ON_CHANGE):
        lib.safety_param_sp(param)
        configure(RADAR_RACE)
        fb = Feedback(RADAR + 5000, bg_per=load[0], burst_n=load[1])
        bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100 - READ_Q4_US, read_us=READ_Q4_US, fb=fb)
        lib.race_cal_seed((READ_Q4_US + seed_off) % PERIOD, TIMED, 200)
        for n in range(1200):
          self.assertEqual(1, bus.cycle(n, op_accel_raw=4096 + 300 * (n // 2 % 2)))  # a hold wanted in every other cycle and more
        gaps.append(fb.max_gap())
      skips += tel.guard_skips
      self.assertLess(gaps[1], 48000)
      self.assertLessEqual(gaps[1], gaps[0] + 3000)
    self.assertGreater(skips, 0)

  def test_a_read_at_neither_place_is_found(self):
    # raced as Every, or a read nobody has seen there: found by the echo, as on any car
    for name, seed, kind, read in (("every", 0, EVERY, 16422), ("elsewhere", 16422, TIMED, 20000 - 9000)):
      with self.subTest(name):
        configure(RADAR_RACE)
        bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100 - at(read), read_us=at(read))
        lib.race_cal_seed(seed, kind, 0 if kind == EVERY else 128)
        off = worst = 0
        for n in range(1200):
          self.assertEqual(1, bus.cycle(n, op_accel_raw=ramp(n)))
          off = off + 1 if min(abs(s - bus.taken) for s in (bus.last_raw or 0, bus.ours_raw)) > NEAR else 0
          worst = max(worst, off * (n > 400))
        self.assertEqual(TIMED, tel.read)
        self.assertLessEqual(worst, 2)
        off = abs(sdiff(tel.read_phase, read))
        self.assertLess(min(off, abs(off - 10000)), 500)

  def test_the_radars_other_bits_are_a_change_too(self):
    # its status, standstill and emergency bits go out in our frame: the PCM may not be left without them on a steady accel
    configure(RADAR_RACE)
    lib.race_cal_seed(16422, TIMED, 128)
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + 350 - at(16422), read_us=at(16422), keep_us=4000)
    real, bit = test_race.crz_info, 0
    try:
      def radar(ctr, *args, **kw):
        dat = bytearray(real(ctr, *args, **kw))
        dat[5] |= bit
        dat[7] = crz_info_checksum(dat)
        return bytes(dat)
      test_race.crz_info = radar
      for n in range(300):
        bus.cycle(n, op_accel_raw=steady(n))
      holds, bit = tel.holds, 0x80  # one that says nothing of an emergency or a stop
      for n in range(300, 310):
        bus.cycle(n, op_accel_raw=steady(n))
    finally:
      test_race.crz_info = real
    self.assertGreaterEqual(tel.holds - holds, 2)
    self.assertLessEqual(tel.holds - holds, 4)

  def test_a_radar_frame_behind_the_read_leaves_the_frame_before(self):
    # its frame past the read for a few cycles, a new command in the last of them: the read found the frame before that
    configure(RADAR_RACE)
    lib.race_cal_seed(16422, TIMED, 128)
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + 350 - at(16422), read_us=at(16422), keep_us=4000,
              radar_late=lambda n: 1500 if 300 <= n < 304 else 0)
    for n in range(330):
      bus.cycle(n, op_accel_raw=4096 + (200 if n < 303 else -800))
      if n > 306:
        self.assertEqual(4096 - 800, bus.taken)

  def test_a_race_taken_up_again_knows_nothing(self):
    # cruise off and on, the PCM on the radar's command meanwhile, openpilot asking for what it last did
    configure(RADAR_RACE)
    lib.race_cal_seed(16422, TIMED, 128)
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + 350 - at(16422), read_us=at(16422), keep_us=4000)
    for n in range(300):
      bus.cycle(n, op_accel_raw=steady(n))
    lib.race_test_set_state(False, True)
    for n in range(300, 320):
      self.assertEqual(0, bus.cycle(n, op_accel_raw=steady(n)))
    bus.taken = 4095
    lib.race_test_set_state(True, True)
    for n in range(320, 340):
      self.assertEqual(1, bus.cycle(n, op_accel_raw=steady(n)))
      if n > 322:
        self.assertEqual(steady(n), bus.taken)

  def test_the_echo_has_the_last_word(self):
    # a PCM that needs three good reads, which nothing says of this one: it is held for until its echo is openpilot's
    for read in READS:
      worst, _ = self.drive(read, 16422, 350, lambda n: 4096 + (200 if n < 300 else -800), cycles=400, cls=ThreeReads)
      self.assertLessEqual(worst, 14)

  def test_nothing_changes_without_it(self):
    lib.safety_param_sp(0)
    _, rate = self.drive(16422, 16422, 350, steady)
    self.assertGreater(rate, 49)


if __name__ == "__main__":
  unittest.main()
