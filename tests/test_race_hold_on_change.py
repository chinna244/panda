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
FAR = 330    # what a hold does not wait for, 0.2 m/s2 of too little brake, and a cycle of hard braking on it,
FAR_UP = 430  # or 0.3 m/s2 too little accel
EVERY_N = 6  # cycles a hold for less than that waits after the last (RACE_HOLD_EVERY)
WARM = 160   # cycles: the trackers lock after about 100


class TwoReads(Bus):
  """A PCM that takes a value only at the second good read in a row (route 00000076 t+138.7 left that open)."""
  def cycle(self, n, **kw):
    before = self.taken
    sent = super().cycle(n, **kw)
    if self.stale and self.stale[-1] >= n - 1:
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
    """(cycles in a row the PCM is far off openpilot's command, worst; holds a second), the radar's frame lead us ahead of the read.
    self.near: the same for off it at all; self.burst: the most holds in a second."""
    r = random.Random(rng)
    configure(RADAR_RACE)
    lib.race_cal_seed(seed % PERIOD, TIMED, half)
    bus = cls(self, radar_phase=RADAR, beacon_phase=RADAR + lead - at(read), radar_per=PERIOD + drift, read_us=at(read),
              radar_late=lambda n: r.randint(0, late), keep_us=4000, **kw)
    off = worst = holds = near = 0
    self.near = 0
    sent, ran = [], []
    for n in range(cycles):
      if n == WARM:
        holds = tel.holds
      self.assertEqual(1, bus.cycle(n, op_accel_raw=cmd(n)))
      sent = [*sent[-1:], bus.ours_raw]
      errs = [bus.taken - s for s in sent]
      off = off + 1 if min(errs) > FAR or max(errs) < -FAR_UP else 0
      near = near + 1 if min(abs(e) for e in errs) > NEAR else 0
      ran.append(tel.holds)
      if n >= WARM:
        worst, self.near = max(worst, off), max(self.near, near)
    self.burst = max(b - a for a, b in zip(ran[WARM:], ran[WARM + 50:], strict=False)) if cycles > WARM + 50 else 0
    return worst, (tel.holds - holds) / (cycles - WARM) * 50

  def test_a_brake_frame_in_the_way_costs_one_more_cycle(self):
    # the DSC's 0x21E due just ahead of the read and 1.6 ms of other frames behind the radar's: the hold that waited for the one
    # lost the read to the other, and the next does not wait
    for read in READS:
      for dsc in range(-2400, 1, 200):
        with self.subTest(read=read, dsc=dsc):
          worst, _ = self.drive(read, 16422, 350, brake(300), cycles=360, train_us=1600, dsc_us=(at(read) + dsc))
          self.assertLessEqual(worst, 3)
          self.assertLessEqual(self.near, 2 * EVERY_N)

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
      self.assertEqual(0, worst)
      self.assertLessEqual(self.near, EVERY_N + 2)
      self.assertLess(rate, 10)

  def test_a_moving_command_never_holds_in_a_burst(self):
    # a launch and gentle to firm braking with the radar's frame on the read throughout: 20 and more in a second is what the radar
    # ended cruise after (routes 00000077 t+733, 00000079 t+256.5); it had 33 here before
    for read in READS:
      for jerk in (0.3, 0.6, 1.0, 1.5):
        for sign in (1, -1):
          with self.subTest(read=read, jerk=jerk, sign=sign):
            worst, _ = self.drive(read, 16422, 350, lambda n, j=jerk, g=sign: 4096 + round(
              1024 * g * 0.5 * j * (1 - abs(((n * 0.02) % 2.0) - 1.0) * 2)), cycles=700)
            self.assertLessEqual(self.burst, 12)
            self.assertEqual(0, worst)
            self.assertLessEqual(self.near, 2 * EVERY_N)

  def test_no_braking_or_release_holds_in_a_burst(self):
    # down to full brake or up out of it at any rate, from steady or already proven: it had 34 here before, and 44 with no cap on the
    # holds for a request far off
    for read in (5984, 16422):
      for jerk in (1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 7.0, 10.0):
        for lead in (300, 500, 700):
          for shape in (brake(300, jerk), lambda n, j=jerk: 4096 + round(1024 * min(0.5, -3.5 + max(0, n - 300) * 0.02 * j)),
                        lambda n, j=jerk: 4096 + round(1024 * (abs(((n * 0.02 * j) % 4.0) - 2.0) - 2.5))):
            with self.subTest(read=read, jerk=jerk, lead=lead):
              for cls in (Bus, TwoReads):
                self.drive(read, 16422, lead, shape, cycles=500, cls=cls)
                self.assertLess(self.burst, 20)

  def test_braking_after_a_long_steady_command(self):
    # the last miss long out of the proof: braking may not wait for the echo to tell of the next
    for read in (5984, 16422):
      for jerk in (3.0, 5.0, 10.0):
        with self.subTest(read=read, jerk=jerk):
          bus, cmd, sent, off, worst = self.moved_bus(read), brake(900, jerk), [], 0, 0
          for n in range(1000):
            bus.cycle(n, op_accel_raw=cmd(n))
            sent = [*sent[-1:], bus.ours_raw]
            off = off + 1 if n > 900 and min(bus.taken - x for x in sent) > FAR else 0
            worst = max(worst, off)
          self.assertLessEqual(worst, 2)

  def test_braking_at_any_rate_whatever_the_echos_age(self):
    # the echo 3 or 4 cycles old, from a command steady past the proof: never far short, whether or not the echo is lost sight of
    lag = test_race.ECHO_LAG
    try:
      for test_race.ECHO_LAG in (2, 3, 4):
        for read in (5984, 16422):
          for jerk in (1.0, 1.5, 1.75, 2.0, 2.25, 2.5, 2.75, 3.0, 4.0, 5.0, 7.0):
            with self.subTest(echo=test_race.ECHO_LAG, read=read, jerk=jerk):
              bus, cmd, worst = self.moved_bus(read), brake(900 + read % 5, jerk), 0
              for n in range(1100):
                bus.cycle(n, op_accel_raw=cmd(n))
                if n > 900:
                  worst = max(worst, bus.taken - bus.ours_raw)
              # 0.4 m/s2, or the three cycles of a hold's spacing on the steepest
              self.assertLessEqual(worst, max(410, 3.2 * 20.48 * jerk))
    finally:
      test_race.ECHO_LAG = lag

  def test_braking_without_the_echo(self):
    # CRZ_EVENTS lost altogether: no miss can show, and braking gets there all the same
    class NoEcho(Bus):
      def rx(self, addr, dat, t):
        if addr != CRZ_EVENTS:
          super().rx(addr, dat, t)
    for read in (5984, 16422):
      with self.subTest(read=read):
        bus, cmd = self.moved_bus(read, NoEcho), brake(300, 5.0)
        for n in range(360):
          bus.cycle(n, op_accel_raw=cmd(n))
        self.assertLess(bus.taken - cmd(359), 205 + NEAR)
        # and out of it again
        for n in range(360, 420):
          bus.cycle(n, op_accel_raw=4096 + 500)
        self.assertLessEqual(abs(bus.taken - 4096 - 500), 51)

  def test_a_pcm_that_takes_nothing_gets_no_more_holds(self):
    # openpilot ends the race on such an echo within 0.3 s; meanwhile the radar is not held back for it every cycle
    class Deaf(Bus):
      def cycle(self, n, **kw):
        sent = super().cycle(n, **kw)
        if n > 300:
          self.taken = self.echoes[-1] = 4096
        return sent
    bus, ran = self.moved_bus(16422, Deaf), []
    for n in range(700):
      bus.cycle(n, op_accel_raw=4096 - (0 if n < 300 else 800 + 200 * (n % 2)))
      ran.append(tel.holds)
    self.assertLessEqual(max(b - a for a, b in zip(ran[WARM:], ran[WARM + 50:], strict=False)), 18)

  def test_holds_of_another_kind_do_not_use_up_its_own(self):
    # held every cycle without the flag, as in the measurement, for longer than any count of them may last
    lib.safety_param_sp(0)
    bus = self.moved_bus()
    for n in range(700):
      bus.cycle(n, op_accel_raw=ramp(n))
    self.assertGreater(tel.holds, 400)
    lib.safety_param_sp(HOLD_ON_CHANGE)
    worst, _ = self.drive(16422, 16422, 350, brake(300), cycles=360)
    self.assertLessEqual(worst, 2)

  def test_no_hold_without_a_miss_where_the_read_is_not_known(self):
    # stored as in the burst, or nothing stored: it held every cycle near 0xFD before
    for kind in (0, None):
      with self.subTest(kind=kind):
        configure(RADAR_RACE)
        if kind is not None:
          lib.race_cal_seed(0, kind, 0)
        bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + 600, read_us=6226, keep_us=4000)
        for n in range(500):
          bus.cycle(n, op_accel_raw=4096 + round(180 * abs(((n / 60) % 2) - 1)))
        self.assertEqual(0, tel.holds)

  def test_never_more_than_18_holds_in_a_second(self):
    # whatever the command and its flags do, the read stored right, wrong, in the burst or not at all: 15 while it moves gently (with
    # its flags changing far faster than the radar's ever did), 18 with hard braking in it
    rng = random.Random(11)
    real, bit = test_race.crz_info, 0

    def radar(ctr, *args, **kw):
      dat = bytearray(real(ctr, *args, **kw))
      dat[5] |= bit
      dat[7] = crz_info_checksum(dat)
      return bytes(dat)
    try:
      test_race.crz_info = radar
      for k in range(60):
        read, kind = rng.choice(READS), rng.choice((None, 0, TIMED, TIMED, TIMED, 2))
        with self.subTest(k=k, read=read, kind=kind):
          configure(RADAR_RACE)
          if kind is not None:
            lib.race_cal_seed(rng.choice((read, 5984, 16422)), kind, 128)
          bus = rng.choice((Bus, TwoReads))(self, radar_phase=RADAR, beacon_phase=RADAR + rng.choice((250, 350, 500, 900)) - at(read),
                                            read_us=at(read), keep_us=4000)
          v, flip, step, ran = 4096, rng.choice((0, 0.02, 0.2, 0.5)), rng.choice((10, 20, 100, 200)), []
          for n in range(500):
            bit = bit ^ 0x80 if rng.random() < flip else bit
            v = min(6000, max(700, v + rng.randint(-step, step)))
            bus.cycle(n, op_accel_raw=v)
            ran.append(tel.holds)
          self.assertLessEqual(max(b - a for a, b in zip(ran[WARM:], ran[WARM + 50:], strict=False)), 15 if step <= 20 else 18)
    finally:
      test_race.crz_info = real

  def test_a_flag_is_held_for_without_a_miss(self):
    # the last miss long out of the proof, a steady accel, and one of the radar's other bits changes: the echo cannot tell of it
    real, bit = test_race.crz_info, 0

    def radar(ctr, *args, **kw):
      dat = bytearray(real(ctr, *args, **kw))
      dat[5] |= bit
      dat[7] = crz_info_checksum(dat)
      return bytes(dat)
    bus = self.moved_bus()
    try:
      test_race.crz_info = radar
      for n in range(900):
        bus.cycle(n, op_accel_raw=steady(n))
      holds, bit = tel.holds, 0x80
      for n in range(900, 910):
        bus.cycle(n, op_accel_raw=steady(n))
    finally:
      test_race.crz_info = real
    self.assertGreaterEqual(tel.holds - holds, 2)

  def test_a_flag_does_not_wait_for_the_next_hold(self):
    # a quick wave has just had one when one of the radar's stop bits changes
    real, bit = test_race.crz_info, 0

    def radar(ctr, *args, **kw):
      dat = bytearray(real(ctr, *args, **kw))
      dat[5] |= bit
      dat[7] = crz_info_checksum(dat)
      return bytes(dat)
    try:
      test_race.crz_info = radar
      for at_n in range(500, 506):
        with self.subTest(at_n=at_n):
          bus, bit, first = self.moved_bus(), 0, None
          for n in range(at_n + 12):
            bit = 0x80 if n >= at_n else 0
            holds = tel.holds
            bus.cycle(n, op_accel_raw=4096 + round(190 * (1 - 2 * (n // 4 % 2))))
            if n > at_n and first is None and tel.holds > holds:
              first = n - at_n
          self.assertLessEqual(first, 3)
    finally:
      test_race.crz_info = real

  def test_holds_are_few(self):
    # a wave quick enough to want one in every cycle, and never far short of brake
    for read in READS:
      with self.subTest(read=read):
        self.drive(read, 16422, 350, lambda n: 4096 + round(190 * (1 - 2 * (n // 4 % 2))), cycles=600)
        self.assertLessEqual(self.burst, 10)

  def test_no_hold_without_a_miss(self):
    # the radar's frame at the place this PCM could read at but does not, and the command moving: nothing is lost, so nothing is held
    for read, seed in ((5984, 5984), (5984, 16422), (16422, 16422), (16422, 5984)):
      with self.subTest(read=read, seed=seed):
        worst, rate = self.drive(read, seed, 350 + 10000, lambda n: 4096 + round(180 * abs(((n / 60) % 2) - 1)), cycles=1200)
        self.assertEqual((0, 0), (worst, rate))

  def moved_bus(self, read=16422, cls=Bus):
    configure(RADAR_RACE)
    lib.race_cal_seed(16422, TIMED, 128)
    return cls(self, radar_phase=RADAR, beacon_phase=RADAR + 350 - at(read), read_us=at(read), keep_us=4000)

  def test_a_miss_is_proof_for_ten_seconds_only(self):
    # misses at this PCM's read, then the radar's frame at the other place, where nothing is lost: held for until the proof is old
    bus = self.moved_bus()
    wave = lambda n: 4096 + round(180 * abs(((n / 60) % 2) - 1))  # noqa: E731
    for n in range(400):
      bus.cycle(n, op_accel_raw=wave(n))
    first = tel.holds
    self.assertGreater(first, 0)
    bus.beacon_phase += 10000
    seen = []
    for n in range(400, 1600):
      bus.cycle(n, op_accel_raw=wave(n))
      seen.append(tel.holds)
    self.assertEqual(seen[620], seen[-1])

  def test_a_miss_is_no_proof_in_the_next_mode(self):
    wave = lambda n: 4096 + round(180 * abs(((n / 60) % 2) - 1))  # noqa: E731
    bus = self.moved_bus()
    for n in range(400):
      bus.cycle(n, op_accel_raw=wave(n))
    self.assertGreater(tel.holds, 0)
    bus = self.moved_bus()
    bus.beacon_phase += 10000
    for n in range(500):
      bus.cycle(n, op_accel_raw=wave(n))
    self.assertLessEqual(tel.holds, 2)  # the race's first reads

  def test_hard_braking_is_held_for_within_four_cycles(self):
    # from a steady command, the first the PCM could miss: the echo has to tell of it first
    for read in READS:
      with self.subTest(read=read):
        bus = self.moved_bus(read)
        cmd = brake(300, 10.0)
        held = None
        for n in range(320):
          before = tel.holds
          bus.cycle(n, op_accel_raw=cmd(n))
          if n > 300 and held is None and tel.holds > before:
            held = n
        self.assertIsNotNone(held)
        self.assertLessEqual(held, 304)

  def test_one_read_is_not_taken_for_enough(self):
    # a small step, for a PCM that needs two reads: it has to get there all the same
    for step in (90, 150, -90, -150):
      with self.subTest(step=step):
        bus = self.moved_bus(cls=TwoReads)
        for n in range(500):
          bus.cycle(n, op_accel_raw=4096 + round(180 * abs(((n / 60) % 2) - 1)) if n < 300 else 4096 + (step if n > 330 else 0))
        self.assertLessEqual(abs(bus.taken - 4096 - step), 51)

  def test_braking_reaches_the_pcm(self):
    # at any moment, with either read stored, for a PCM that takes the first good read and one that needs two
    for cls, most in ((Bus, 2), (TwoReads, 8)):
      for read in READS:
        for seed in (5984, 6226, 16422):
          for lead in (240, 300, 500, 700):
            with self.subTest(cls=cls.__name__, read=read, seed=seed, lead=lead):
              worst, _ = self.drive(read, seed, lead, brake(300 + lead % 7), cycles=420, cls=cls)
              self.assertLessEqual(worst, most)
              self.assertLessEqual(self.near, 2 * EVERY_N)

  def test_any_phase_drift_and_jitter(self):
    rng = random.Random(3)
    for k in range(120):
      read, seed, lead = rng.choice(READS), rng.choice((5984, 6226, 16422)), rng.randint(-1500, 3500)
      drift, late, train = rng.uniform(-3, 3), rng.choice((0, 200, 600)), rng.choice((0, 0, 700))
      with self.subTest(k=k, read=read, seed=seed, lead=lead, drift=drift, late=late, train=train):
        worst, _ = self.drive(read, seed, lead, ramp, drift=drift, late=late, rng=k, train_us=train)
        self.assertLessEqual(worst, 6)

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
      self.assertLessEqual(gaps[1], gaps[0] + 5000)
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
        self.assertLessEqual(worst, 4)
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

  def behind_then(self, before, after, bit=0):
    """The radar's frame past the read for four cycles, a change in the last: what the PCM has 10 cycles on, and the holds since."""
    configure(RADAR_RACE)
    lib.race_cal_seed(16422, TIMED, 128)
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + 350 - at(16422), read_us=at(16422), keep_us=4000,
              radar_late=lambda n: 1500 if 300 <= n < 304 else 0)
    real, on, holds = test_race.crz_info, 0, 0
    try:
      def radar(ctr, *args, **kw):
        dat = bytearray(real(ctr, *args, **kw))
        dat[5] |= on
        dat[7] = crz_info_checksum(dat)
        return bytes(dat)
      test_race.crz_info = radar
      for n in range(314):
        on = bit if n >= 303 else 0
        holds = tel.holds if n == 304 else holds
        bus.cycle(n, op_accel_raw=4096 + (before if n < 303 else after))
    finally:
      test_race.crz_info = real
    return bus.taken - 4096, tel.holds - holds

  def test_a_small_change_behind_the_read_is_not_taken_for_read(self):
    # too small for a hold at once: it still comes, as the read found the frame before
    self.assertEqual(60, self.behind_then(200, 60)[0])
    self.assertEqual(200, self.behind_then(60, 200)[0])

  def test_a_bit_changed_behind_the_read_is_not_taken_for_read(self):
    self.assertGreaterEqual(self.behind_then(200, 200, bit=0x80)[1], 2)

  def test_a_launch_reaches_the_pcm(self):
    # as braking does, for a PCM that takes the first good read and one that needs two
    for cls, most in ((Bus, 2), (TwoReads, 6)):
      for read in READS:
        for lead in (240, 300, 500, 700):
          with self.subTest(cls=cls.__name__, read=read, lead=lead):
            worst, _ = self.drive(read, 16422, lead, lambda n: 4096 + round(1024 * min(1.8, max(0, n - 300) * 0.1)), cycles=360, cls=cls)
            self.assertLessEqual(worst, most)
            self.assertLessEqual(self.near, 2 * EVERY_N)

  def test_an_unknown_command_is_held_for_at_once(self):
    # nothing known of what the PCM has: two holds in a row, not one and a wait
    configure(RADAR_RACE)
    lib.race_cal_seed(16422, TIMED, 128)
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + 350 - at(16422), read_us=at(16422), keep_us=4000)
    for n in range(300):
      bus.cycle(n, op_accel_raw=steady(n))
    lib.race_test_set_state(False, True)
    for n in range(300, 320):
      bus.cycle(n, op_accel_raw=steady(n))
    lib.race_test_set_state(True, True)
    holds = tel.holds
    for n in range(320, 324):
      bus.cycle(n, op_accel_raw=steady(n))
    self.assertGreaterEqual(tel.holds - holds, 2)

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

  def test_nothing_changes_without_it(self):
    lib.safety_param_sp(0)
    _, rate = self.drive(16422, 16422, 350, steady)
    self.assertGreater(rate, 49)


if __name__ == "__main__":
  unittest.main()
