"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The race slot driver against each PCM we have race drives from (tests/race_pcms/<pcm>.json, written by openpilot's
sunnypilot/system/race_probe/pcm_fixture.py): that car's beacon and radar periods, how late 0xFD and the radar's frame
start, the trains behind the radar's frame, where its CRZ_EVENTS (0x21F) starts after 0xFD, the DSC's 0x21E on its
own clock, and every read the panda measured on it, with the burst's read every PCM starts from.

For each PCM and read the radar's frame drifts across the whole period against 0xFD, the read seeded as measured.
Across it the PCM never reads the radar's frame and a hold is rarely missed. A hold timed to the read never holds back
the PCM's CRZ_EVENTS (0x21F): it waits for it (race_bus_hold.h, the slot's keep_addrs). The radar ended cruise on
PW67 (route 00000043, FCW_ALARM 6) twice as such holds began to catch 0x21F, then 0x21E. The burst's hold is as it
has been driven on every PCM, and the DSC's 0x21E, on its own clock, is caught where no wait can cover the read; both
are held to today's counts (HELD_BACK_MAX). Each measured read is also measured again on the Car of test_race_cal.py
with that drive's radar phase and echo rhythm.
"""
import glob
import json
import os
import random
import unittest

from panda.tests import test_race_cal
from panda.tests.test_race import (CRZ_EVENTS, DSC_BRAKE, PERIOD, RADAR, READ_US, RADAR_RACE, Bus, configure, lib, order_flips,
                                   ramp, tel)
from panda.tests.test_race_cal import DONE, MEASURED, READ_BURST, READ_TIMED, Car

FIXTURES = sorted(glob.glob(os.path.join(os.path.dirname(__file__), "race_pcms", "*.json")))
READ_MERGE_US = 200   # measured reads within this of a group's first are one read
WARM_US = 400         # each sweep's first part, while the panda learns the schedules, is not judged
# Each sweep is one run of the panda from power-up across part of the period. The radar's frame is placed against
# 0xFD's tick of its own cycle, from 13.4 ms ahead of it to 7 ms behind it, so that a cycle's frames stay clear of
# the next cycle's on the Bus.
EDGES = (7000, 0, -6500, -13000)
MIN_DRIFT = 1.0       # us a cycle: a slower car's drift is sped up to this, its 0x21E's in proportion
STALE_MAX = 2         # reads of the radar's frame per sweep, past its first part: as test_race.py's drift test
MISS_SHARE = 0.01     # holds missed, of those run
# 0xFD's start after its tick on the car is mostly the bus: a frame on it, or lower IDs pending (0x75, 0x76, 0x78...),
# and the radar's frame waits for those too, then loses to 0xFD. The Bus's beacon_late holds 0xFD back with the radar's
# frame free to go (the PCM's own latency), so only this much of it is taken, as test_race.py does.
BEACON_LATE_MAX = 250
DELAY_US = 1000      # a kept frame starting this much after it was due was held back (the radar's frame and ours are ~0.7 ms)
SKIP_E_US = 17000     # a 0x21E this far from the cycle's first or last frame belongs to the next cycle: none this one

# Answers in the fixtures that were not the read. The owner's PX2G, drive 00000200: its read was 10984 us after 0xFD
# (9 ms before it: 10990, 11051 and 11121 at the drive's other stops), the radar's frame 1.4 to 2.7 ms ahead of it,
# and the measurement took the last place its own frame fitted for the read. Measured again, that car's read is found.
NOT_THE_READ = {("PX2G-188K2-H", 9135): 10984, ("PX2G-188K2-H", 8896): 10984}

# Cycles a hold may hold back a kept frame in, across the period: today's count (in the comment) and a margin. Any
# other is 0: a hold timed to the read always waits for 0x21F. The burst's hold runs to 0xFD as it always has (PX2G,
# PXM7, PYKB driven with it for hours, no FCW_ALARM 6). 0x21E drifts on the DSC's clock and is caught where it is due
# between the latest a hold can start and the read (keep_caught), as on PXM7, 278 s held without a drop.
HELD_BACK_MAX: dict[tuple[str, str, str], int] = {
  ("PW67-188K2-E", "timed 6226", "0x21e"): 667,  # 606
  ("PX2G-188K2-H", "burst", "0x21f"): 46,  # 41
  ("PX2G-188K2-H", "burst", "0x21e"): 741,  # 674
  ("PXM7-188K2-E", "burst", "0x21f"): 30,  # 25
  ("PXM7-188K2-E", "burst", "0x21e"): 1155,  # 1050
  ("PXM7-188K2-E", "timed 15784", "0x21e"): 879,  # 799
  ("PXM7-188K2-E", "timed 15894", "0x21e"): 905,  # 823
  ("PXM7-188K2-E", "timed 16178", "0x21e"): 975,  # 886
  ("PYKB-188K2-B", "burst", "0x21f"): 304,  # 276
  ("PYKB-188K2-B", "burst", "0x21e"): 2155,  # 1959
  ("PYKB-188K2-B", "timed 5734", "0x21e"): 1364,  # 1240
}


def draw(rng, q):
  """A value from percentiles {"p5": .., "p50": .., ...}, linear between them, held at the outer ones."""
  pts = sorted((int(k[1:]) / 100, v) for k, v in q.items() if k.startswith("p") and v is not None)
  u = rng.random()
  if u <= pts[0][0]:
    return pts[0][1]
  for (u0, v0), (u1, v1) in zip(pts, pts[1:], strict=False):
    if u <= u1:
      return v0 + (v1 - v0) * (u - u0) / (u1 - u0)
  return pts[-1][1]


def load(path):
  with open(path) as f:
    return json.load(f)


def measured(fx):
  """The fixture's measurements, an answer that was not the read (NOT_THE_READ) as the read it was."""
  return [dict(r, phase_us=NOT_THE_READ.get((fx["pcm"], r["phase_us"]), r["phase_us"])) for r in fx["reads"]]


def reads_of(fx):
  """The burst's read, which every PCM starts from, and each timed read measured on it, close ones merged."""
  timed = sorted(r["phase_us"] for r in measured(fx) if r["kind"] == "timed")
  merged: list[list[int]] = []
  for p in timed:
    if merged and p - merged[-1][0] <= READ_MERGE_US:
      merged[-1].append(p)
    else:
      merged.append([p])
  return [("burst", None)] + [("timed", g[len(g) // 2]) for g in merged]


class Sweep:
  """One PCM's bus for the Bus of test_race.py, and the radar's frame drifting across the period against it."""

  def __init__(self, fx, seed=0):
    self.fx = fx
    self.rng = random.Random(seed)
    real = fx["radar"]["drift_us_per_cycle"]
    self.drift = (-1 if real < 0 else 1) * max(MIN_DRIFT, abs(real))
    f = fx["keep"]["0x21f"]
    self.f_start = f["start_us"]
    e = fx["keep"]["0x21e"]
    # 0x21E: on the DSC's clock, drifting against 0xFD as much faster than the radar as on the car
    scale = self.drift / real if abs(real) > 0.1 else 1.0
    self.e_drift = (e["drift_us_per_cycle"] or 0.0) * scale
    late = e.get("late_us") or {}
    if any(late.get(k) is None for k in ("p5", "p50", "p95")):  # never seen near the radar's frame unheld: as 0x21F spreads
      late = {k: self.f_start[k] - self.f_start["p5"] for k in ("p5", "p50", "p95")}
    self.e_late = late
    self.e_last = None

  def edges(self):
    """(start, end) of the radar's frame against 0xFD's tick, per sweep: together the whole period, judged."""
    edges = EDGES if self.drift < 0 else EDGES[::-1]
    sign = -1 if self.drift < 0 else 1
    out = []
    for k in range(len(edges) - 1):
      start = edges[k] - sign * WARM_US * (k > 0)
      end = edges[k + 1] + sign * WARM_US * (k == len(edges) - 2)
      out.append((start, end))
    return out

  def bus(self, test, start, read_us):
    fx = self.fx
    beacon_per = fx["beacon"]["period_us"]
    self.start, self.e_last = start, None
    self.e_phase = start + self.rng.uniform(0, PERIOD)
    self.f_due = {}
    rng = self.rng

    def keep_late(n):
      self.f_due[n] = draw(rng, self.f_start)
      return round(self.f_due[n])

    def dsc_late(n):
      r = start + self.drift * n                       # the radar's frame against this cycle's tick
      line = self.e_phase + self.e_drift * n
      e = line + round((r - line) / PERIOD) * PERIOD     # the 0x21E nearest the radar's frame
      e += draw(rng, self.e_late)
      first, last = min(r, 0), max(r, self.f_due.get(n, 0))
      at = n * beacon_per + e
      if e < last - SKIP_E_US or e > first + SKIP_E_US or (self.e_last is not None and at - self.e_last < PERIOD / 2):
        return None
      self.e_last = at
      return round(e)

    return Bus(test, radar_phase=RADAR, beacon_phase=RADAR - start, radar_per=beacon_per + self.drift, beacon_per=beacon_per,
               read_us=read_us, keep_us=0, dsc_us=0, keep_late=keep_late, dsc_late=dsc_late,
               train_us=fx["train"]["train_us"] or 0,
               radar_late=lambda n: round(draw(rng, fx["radar"]["late_us"])),
               beacon_late=lambda n: min(BEACON_LATE_MAX, round(draw(rng, fx["beacon"]["late_us"]))))


_SWEEPS: dict = {}


class TestRacePcms(unittest.TestCase):
  def sweep(self, fx, kind, phase):
    """Every part of the period, the read as measured: what each sweep came to. Run once per PCM and read."""
    key = (fx["pcm"], kind, phase)
    if key not in _SWEEPS:
      _SWEEPS[key] = self.run_sweep(fx, kind, phase)
    return _SWEEPS[key]

  def run_sweep(self, fx, kind, phase):
    sweep = Sweep(fx)
    read_us = READ_US if kind == "burst" else phase
    results = []
    for start, end in sweep.edges():
      configure(RADAR_RACE)
      if kind == "timed":
        lib.race_cal_seed(phase % PERIOD, READ_TIMED, 200)
      bus = sweep.bus(self, start, read_us)
      cycles = round(abs(end - start) / abs(sweep.drift))
      warm = round(WARM_US / abs(sweep.drift))
      for n in range(cycles):
        self.assertEqual(1, bus.cycle(n, op_accel_raw=ramp(n)), (fx["pcm"], kind, phase, start, n))
      held = set(bus.held)
      flips = {a: [n for n in order_flips(bus, a) if n >= warm] for a in (CRZ_EVENTS, DSC_BRAKE)}
      results.append({
        "from": start, "to": end, "holds": tel.holds, "misses": tel.hold_misses, "over": tel.read_over,
        "stale": [n for n in bus.stale if n >= warm],
        # a flip a hold took part in (either cycle held), and the bus's own: frames this close go either way on the
        # car too, race or not (on real drives too, hundreds of times as the radar's frame passes 0x21F, with the
        # radar's cruise on and nothing ended), and the hold has nothing to keep there
        "flips": {a: [n for n in f if n in held or n - 1 in held] for a, f in flips.items()},
        "own_flips": {a: len([n for n in f if n not in held and n - 1 not in held]) for a, f in flips.items()},
        # kept frames a hold held back: started over DELAY_US after due in a held cycle (a frame or two of the bus's own
        # is less)
        "delayed": {a: len([1 for n, x, due, st, _, _ in bus.keep_log if x == a and n >= warm and n in held and st - due > DELAY_US])
                    for a in (CRZ_EVENTS, DSC_BRAKE)},
        "kept": {"waits": tel.keep_waits, "late": tel.keep_late, "caught": tel.keep_caught, "yields": tel.keep_yields},
      })
    return sweep, results

  @staticmethod
  def summary(fx, kind, phase, results):
    return f"{fx['pcm']} read {kind} {phase}: " + "; ".join(
      f"{r['from']}..{r['to']} us: holds {r['holds']}, misses {r['misses']}, stale {r['stale'][:5]}, " +
      f"held back 0x21f {r['delayed'][CRZ_EVENTS]} 0x21e {r['delayed'][DSC_BRAKE]}, " +
      f"held flips 0x21f {len(r['flips'][CRZ_EVENTS])} 0x21e {len(r['flips'][DSC_BRAKE])}, kept {r['kept']}" for r in results)

  def check_reads(self, path, kind, phase):
    """Never the radar's frame read, past each sweep's first frames (the drift test's two: the first cycle the radar's
    frame gets in is seen before it can be predicted), and a hold rarely missed."""
    fx = load(path)
    _, results = self.sweep(fx, kind, phase)
    msg = self.summary(fx, kind, phase, results)
    self.assertGreater(sum(r["holds"] for r in results), 1000, msg)  # the hold covers its window of the period
    for r in results:
      self.assertLessEqual(len(r["stale"]), STALE_MAX, msg)
      self.assertLessEqual(r["misses"], max(3, MISS_SHARE * r["holds"]), msg)
      self.assertEqual(300, r["over"], msg)  # a read on time is held for no longer than ever

  def check_held_back(self, path, kind, phase, name):
    """A kept frame held back by a hold in no more cycles than HELD_BACK_MAX allows (0 unless listed)."""
    fx = load(path)
    _, results = self.sweep(fx, kind, phase)
    addr = CRZ_EVENTS if name == "0x21f" else DSC_BRAKE
    read = kind + ("" if phase is None else f" {phase}")
    got = sum(r["delayed"][addr] for r in results)
    self.assertLessEqual(got, HELD_BACK_MAX.get((fx["pcm"], read, name), 0), self.summary(fx, kind, phase, results))

  def measure(self, path, read):
    """The measurement on that car finds the read it found there."""
    fx = load(path)
    test_race_cal.configure()
    every = 20000 if read["renew"] <= 1 else 50000 if read["renew"] <= 3 else read["renew"] * 20000
    pcm_read = READ_US if read["kind"] == "burst" else (read["phase_us"] if read["phase_us"] < PERIOD // 2 else read["phase_us"] - PERIOD)
    beacon = RADAR + (PERIOD - read["radar_after_beacon_us"]) % PERIOD
    car = Car(self, radar_phase=RADAR, beacon_phase=beacon, read=pcm_read, echo_every=every,
              beacon_per=round(fx["beacon"]["period_us"]), radar_per=round(fx["beacon"]["period_us"]))
    car.echo_due = beacon + fx["keep"]["0x21f"]["start_us"]["p50"]
    for _ in range(150):
      car.run(10)
      if tel.cal_state == DONE:
        break
    self.assertEqual(0, car.meets)
    if read["kind"] == "burst":
      self.assertEqual((DONE, MEASURED, READ_BURST), (tel.cal_state, tel.cal_source, tel.read), read)
    else:
      self.assertEqual((DONE, MEASURED, READ_TIMED), (tel.cal_state, tel.cal_source, tel.read), read)
      err = (tel.read_phase - read["phase_us"] + PERIOD // 2) % PERIOD - PERIOD // 2
      self.assertLessEqual(abs(err), 250, (read, tel.read_phase))


def _slug(s):
  return "".join(c if c.isalnum() else "_" for c in s.lower()).strip("_")


for _path in FIXTURES:
  _fx = load(_path)
  for _kind, _phase in reads_of(_fx):
    _base = f"test_{_slug(_fx['pcm'])}_{_kind}" + ("" if _phase is None else f"_{_phase}")
    setattr(TestRacePcms, f"{_base}_reads", lambda self, p=_path, k=_kind, ph=_phase: self.check_reads(p, k, ph))
    for _name in ("0x21f", "0x21e"):
      setattr(TestRacePcms, f"{_base}_holds_back_{_name}",
              lambda self, p=_path, k=_kind, ph=_phase, n=_name: self.check_held_back(p, k, ph, n))
  for _r in (r for r in measured(_fx) if r["kind"] in ("burst", "timed")):
    _name = f"test_{_slug(_fx['pcm'])}_measures_{_r['kind']}_{_r['route'][:8]}_{round(_r['t_s'])}s"
    setattr(TestRacePcms, _name, lambda self, p=_path, r=_r: self.measure(p, r))


if __name__ == "__main__":
  unittest.main()
