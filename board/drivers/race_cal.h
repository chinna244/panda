#ifndef BOARD_DRIVERS_RACE_CAL_H
#define BOARD_DRIVERS_RACE_CAL_H

// Part of the race slot driver (board/drivers/race.h).

#include "board/drivers/race_declarations.h"
#include "board/drivers/race_timing.h"
#include "board/drivers/race_bus_hold.h"
#include "board/drivers/race_read.h"

// Measuring the receiver's read before the race is used (slot echo_addr). A receiver that reads
// the newest frame on its own clock takes ours only if ours is done before that read; where the
// read sits against its beacon differs from one receiver to the next, and the hold has to be
// timed to it. The mode says which of the sender's frames the receiver does not act on
// (safety_race_idle: on the Mazda slot the car is stopped and the radar's cruise is off), and
// openpilot asks for a value that moves with every frame. On those frames only, ours is sent late
// on purpose: if the read falls between the sender's frame and ours the echo stops moving, and if
// not it follows ours. Each placement halves where the read can be, in the beacon's time, so the
// sender drifting against the receiver meanwhile does not matter.
//
// Three answers. Timed: the read is on a free bus, this long after the beacon's start. Burst: it
// is where our frame cannot be put, behind the beacon, so the beacon's burst covers it and the
// hold stays the one that ends at the beacon. None: the echo followed ours wherever ours could be
// put, so a read is in the one place ours cannot go, the sender's own frame, or there is none (below).
// cal_lo and cal_width say where that place was and the hold is aimed there (race_bus_hold.h); the
// sender drifts against the receiver and starts each drive somewhere else, so another drive looks there.
//
// Our frame has the sender's ID, so the two must never start together: one sent late that is
// still waiting for the bus as the sender's next frame comes due is dropped (the guard).
//
// Nothing is assumed about the echo. Its rhythm is measured first (race_cal_rhythm): with ours right
// behind the sender's frame, as in the race, it has to follow ours, and how often it is renewed sets
// how long it must stand before it counts as still. An echo that follows nothing ends the measurement.
// And the read is never taken on trust: two last placements, one either side, must agree with it.
//
// A fourth answer comes from two. A receiver with one read a period gives the same answer at every stop. One
// that checks each frame it finds, every few ms, and drops the sender's as a repeat of ours (a Denso PCM, every
// 5 ms: mazda_re reports/race_vs_pcm_PW8G.md) has no read: ours right behind the sender's frame always wins. Sent
// late, though, ours loses once it shares a check with the sender's next frame, so the measurement finds the last
// check before that frame, a place that moves as the sender drifts against the receiver (tester's PX2H-188K2-H,
// 2026-12-17: 7.1 ms, burst, 7.2, burst, 17.2, 13.1 over two short drives, and no race lost). Two answers under
// one mode that differ, each within a check's period before the sender's next frame, are Every
// (race_bus_hold.h): no hold. A receiver taken to be one, here or by openpilot (the seed), stays one while its
// answers can be checks: within 10 ms and the bounds of the sender's next frame, or no read found at all. Its
// checks may be further apart than the 5 ms two answers must show (a tester's SH32-188K2-B answered 5.8 and
// 16.0 ms and nothing else, and lost Every to an answer 6.8 ms ahead of the radar's frame: 825 holds for nothing).
//
// A still echo has a second cause. A read just ahead of the sender's next frame falls behind that frame once
// the sender has drifted, or jittered, that much earlier, and then finds the sender's frame wherever ours is
// put. The bounds are a stretch of the period that starts at the sender's frame: an echo that follows ours
// says the read is ahead of the sender's next frame, which ends them there, and a still echo with that frame
// ending inside them is not taken at once (a read 0.3 ms ahead of the radar's frame, the radar 2 us a cycle
// fast, came out at the end of the burst: sim, 2026-12-17). Ours goes behind the sender's frame first, to end
// where the bounds did. The echo follows it and the read is not up there: the placement is made again and
// counts. It does not, and the read is at the sender's frame, where the measurement starts over to find it.
//
// And a read the bus has the sender's frame end now ahead of and now behind cannot be placed this way at all:
// each cycle answers for itself. It shows in placements whose echo both follows and stands still. Next to the
// read that is ours ending about where it is; anywhere else it is that read, and an answer is not given.
//
// Every stop measures again, up to RACE_CAL_RUNS_MAX, and an answer is not the hold's for being the latest
// (race_cal_give). The first under a mode with no read handed over is. After that the hold follows an answer
// that agrees with the read in use, one that lands on one of the slot's reads (a receiver that placed its read
// anew at power-up: the owner's PX2G-188K2-H, burst on every drive but two, answered 10990 to 11158 us on those,
// its read 9 ms before 0xFD), or the second of two alike. Any other is one answer: the same PX2G gave 9135 and
// 8896 between those, with the radar's frame right there, and the hold went 2 ms ahead of the read; in the
// simulator such an answer and the right one after it made a one-read PCM Every, with no hold at all.
//
// An answer may be a guess: bounds too wide to be one, with one of the slot's reads in them (race_cal_unresolved).
// It is that read by its own making, so landing on one says nothing for it, and nor does another like it. A receiver
// with its read elsewhere is given a wrong one that way (tester's SHBT-188K2-F, read 13.8 ms after 0xFD: 15984 on 5
// of 33 answers, three races lost on it in drive 000000b7). So a guess does not move a hold off a read some
// measurement under this mode has bounded, and the first bounded answer replaces a guess that nothing else backed.
// The fleet's answers by 2026-12-21, on the nine other parts that are measured, replayed with and without this: the
// same read in use after every one.
//
// openpilot keeps the read in use for the car's next drives (request 0xad, race_cal_seed), and
// race_read.h still watches every race for a read that is not where this put it.

#define RACE_CAL_SETTLE 8U        // sender frames after a placement before its echo is judged
#define RACE_CAL_JUDGE 6U         // answers judged for a placement: the echo moving, or standing still (race_cal.still)
#define RACE_CAL_FRESH_MAX 1U     // of those answers, the most that may be still while the echo follows ours
// The echo's rhythm, measured first. A receiver need not renew its echo in every frame (a PX2G does every
// 50 ms: every second or third), so how many unmoved frames say "still" is counted, not assumed: over
// this many echo frames with ours right behind the sender's frame, where the echo follows it.
#define RACE_CAL_RHYTHM_N 30U     // echo frames counted: one turn of openpilot's request and back
#define RACE_CAL_RHYTHM_MOVES 3U  // moves to a frame of ours in them, at least, for an echo that follows
#define RACE_CAL_STILL_MIN 3U     // frames. Still is twice the frames between two moves: a request that turns
                                  // around between two renewals shows the same value twice
#define RACE_CAL_RUNS_MAX 6U      // measurements ended under one mode: each new stop gets one, up to this
#define RACE_CAL_DONE_US 120      // the read is placed once bounded this closely
#define RACE_CAL_COARSE_US 600    // and as closely as this will do when no placement can do better
#define RACE_CAL_VERIFY_US 150    // the last two placements end this far either side of the bounds
#define RACE_CAL_BAND_US 40       // the sender's frame may end this far into the bounds and still count as below them:
#define RACE_CAL_JITTER_US 1000   // its earliest end of a placement, when the bus has it land no further apart than this.
                                  // What that leaves unlooked at is right behind its frame, where ours cannot go anyway
#define RACE_CAL_QUEUE_US 200     // from the fire to our frame's start on a free bus
#define RACE_CAL_BLOCK_US 300      // our frame ending this much later than aimed was kept off the bus there
#define RACE_CAL_TAIL_US 150      // our frame is aimed to end at least this long before the sender's next can start
#define RACE_CAL_GUARD_US 30U     // and one that could not be done this long before it is dropped
// When the sender's next frame can start: its predicted earliest start (race_timing.h: the earliest of its last 16
// carried forward) less this. Other ECUs' frames sit on its release for many cycles, and the prediction with them; the
// cycle one of them is gone the sender's frame starts that much ahead of it (fleet, 12 cars: 0.9 ms at most, and the
// tracker takes no more than 1 ms for the bus's doing).
#define RACE_CAL_EARLY_US RACE_SPREAD_MAX_US
#define RACE_CAL_GUARD_AHEAD_US 50  // a guard due sooner than this is the drop, now: a compare value already past does not match
// Where ours cannot be put: from RACE_CAL_EARLY_US and the tail before the sender's next frame can start, to this
// long after that frame has ended, when ours behind it is done (the queue, our frame, a frame of the bus's between).
#define RACE_CAL_REACH_US 600
#define RACE_CAL_ZONE_US 3000     // bounds no wider than this, that place included, still say where to hold
#define RACE_CAL_BURST_LEAD_US 600  // the beacon's burst: from this long before its start
#define RACE_CAL_BURST_MAX_US 4500  // to this long after it
#define RACE_CAL_STEPS_MAX 32U    // placements before a measurement gives up
#define RACE_CAL_TRIES_MAX 3U     // measurements before the mode gives up
#define RACE_CAL_QUIET_MAX 25U    // sender frames with none of ours before a measurement stops
#define RACE_CAL_CHECK_US 6500    // an answer this close before the sender's next frame may be a check, not a read: 5 ms and the bounds
#define RACE_CAL_APART_US 2500    // and two answers this far apart are not one read
#define RACE_CAL_STAY_US 11500    // a receiver taken to check every frame stays one while its answers are this close: 10 ms and the bounds
#define RACE_CAL_SAME_US 800      // two places this close are one read: a car's answers for one read are (0.75 ms, 24 of them), a wrong one 1 ms off is not
#define RACE_CAL_SLOT_US 600      // an answer whose bounds come this close to one of the slot's reads is that read
                                  // (the fleet's: 0.5 ms at most; the wrong ones seen: 0.9 ms and more)

#define RACE_CAL_OUT_NONE 0U
#define RACE_CAL_OUT_FRESH 1U   // the echo followed ours: the read is not between the sender's frame and ours
#define RACE_CAL_OUT_STALE 2U   // it stood still: the read is between them
#define RACE_CAL_OUT_MIXED 3U

#define RACE_CAL_SEARCH 0U
#define RACE_CAL_VERIFY_LO 1U
#define RACE_CAL_VERIFY_HI 2U
#define RACE_CAL_RHYTHM 3U        // first: ours right behind the sender's frame, as in the race,
#define RACE_CAL_RHYTHM_HOLD 4U   // and with a hold, should the read be right there
#define RACE_CAL_CONFIRM 5U       // within the search: ours at the top of the bounds, for a still echo in doubt
#define RACE_CAL_HOLD_US 1000U    // the rhythm's hold: the sender's frame kept back this long
#define RACE_CAL_DOUBT_US 60      // the sender's next frame ending this far inside the bounds leaves a still echo in doubt
#define RACE_CAL_MIXED_US 400     // a placement that ended this far from the answer had no cause to answer both ways

// Times are u: us after origin, a phase after the beacon's start. The read is at u in [lo, hi).
typedef struct {
  uint32_t origin;
  int32_t lo;
  int32_t hi;
  int32_t target;   // where our frame should end, this placement
  int32_t a;        // this cycle: the sender's frame's end, the copy at or below the target
  bool a_set;
  int32_t a_min;    // over the placement's cycles: the sender's frame's end,
  int32_t a_max;
  int32_t c_min;    // and ours,
  int32_t c_max;
  int32_t s_min;    // and the end of the sender's frame nearest the target
  uint32_t cycles;  // frames of ours done this placement
  uint32_t quiet;   // sender frames since the last one
  uint32_t fresh;   // echoes judged this placement, by kind
  uint32_t stale;
  uint32_t other;   // moved, but to nothing of ours
  uint8_t echo_prev;
  bool echo_known;
  uint32_t still;   // echo frames since it last moved, up to an answer
  uint32_t still_max;  // how many of those say it stands still (the rhythm)
  uint32_t frames;  // the rhythm: echo frames counted,
  uint32_t moves;   // and the moves to a frame of ours in them
  uint8_t prev;     // the last placement's outcome
  uint32_t flip;    // frames of ours into this placement when the echo first answered the other way; 0: not yet
  uint8_t stage;
  uint32_t steps;
  uint32_t stuck;   // placements in a row that bounded the read no closer
  uint32_t noise;
  uint32_t drops;   // frames of ours the guard dropped, this target
  int32_t top;      // the lowest target our frame could not be put at: the bus is busy from there up
  uint32_t dur;     // the sender's frame, us on the bus
  bool ever_stale;
  int32_t mix_min;  // where ours ended in the placements the echo answered both ways,
  int32_t mix_max;
  int32_t again;    // the placement to make again once its still echo is out of doubt,
  bool sure;        // which it then is
  // this placement's cycles: the earliest ours has had to be done by, and the latest the sender's frame ended.
  // From the first to RACE_CAL_REACH_US behind the second, a period on, ours cannot be put
  int32_t limit;
  int32_t behind;
  bool limited;     // those are this placement's; not yet: the placement before's still
  bool lo_set;      // an echo that followed ours has moved the bounds' start
  bool guess;       // the answer is the slot's read in bounds too wide to be one
} RaceCal;
static RaceCal race_cal;

static bool race_cal_in_rhythm(void) {
  return (race_cal.stage == RACE_CAL_RHYTHM) || (race_cal.stage == RACE_CAL_RHYTHM_HOLD);
}

// The echo followed ours: the sender's next frame is past the read. Its latest end, not its earliest: the echo
// standing still takes frames in a row, so one cycle with the sender's frame ending ahead of the read does not
// show, and with the earliest end taken a read 12 us behind it was put out of the bounds (sim, a PW67's bus, the
// radar's frame drifting across the read during the measurement). (Ours below the bounds says so of the read a
// period on, which is no bound here.)
static void race_cal_followed(const RaceSlot *slot) {
  if (race_cal.c_min >= race_cal.lo) {
    race_cal.hi = MIN(race_cal.hi, race_cal.a_max + (int32_t)slot->period_us);
  }
}
static uint8_t race_cal_state = RACE_CAL_NEEDED;
static uint8_t race_cal_tries = 0U;
static uint8_t race_cal_runs = 0U;   // measurements ended under this mode, with an answer or without
static bool race_cal_guard = false;  // the fire timer is armed for the drop, not for a fire
// The last answer under this mode.
typedef struct {
  bool known;
  uint8_t kind;
  uint32_t at;   // its place after the beacon's start,
  bool near;     // whether that was just ahead of the sender's next frame,
  bool guess;    // and whether it was a guess
} RaceCalLast;
static RaceCalLast race_cal_last;
// What the read in use rests on, once a measurement has placed it (RACE_CAL_SRC_MEASURED)
#define RACE_CAL_ON_GUESS 0U    // a guess alone
#define RACE_CAL_ON_BACKED 1U   // a guess that agreed with the read before it or the answer before it
#define RACE_CAL_ON_BOUNDS 2U   // a measurement that bounded it
static uint8_t race_cal_on = RACE_CAL_ON_GUESS;

static int32_t race_cal_mod(int32_t x, int32_t per) {
  int32_t r = x % per;
  if (r < 0) {
    r += per;
  }
  return r;
}

// t as a phase after the beacon's start.
static int32_t race_cal_phase(const RaceSlot *slot, uint32_t t) {
  return race_cal_mod(race_diff(t, race_track_next(&race_beacon)), (int32_t)slot->period_us);
}

static void race_cal_place(int32_t target) {
  race_cal.target = target;
  race_cal.a_set = false;
  race_cal.a_min = 0x7FFFFFFF;
  race_cal.a_max = -0x7FFFFFFF;
  race_cal.c_min = 0x7FFFFFFF;
  race_cal.c_max = -0x7FFFFFFF;
  race_cal.s_min = 0x7FFFFFFF;
  race_cal.cycles = 0U;
  race_cal.fresh = 0U;
  race_cal.stale = 0U;
  race_cal.other = 0U;
  race_cal.still = 0U;
  race_cal.frames = 0U;
  race_cal.moves = 0U;
  race_cal.flip = 0U;
  race_cal.limited = false;
  race_cal.steps += 1U;
  race_telemetry.cal_steps = (uint16_t)MIN(race_cal.steps, 0xFFFFU);
}

// A frame of ours already queued keeps its guard (race_cal_guard_fire), and one still to fire is not sent (race_timer_fire).
static void race_cal_leave(uint8_t state, uint8_t why) {
  race_cal_state = state;
  race_cal_active = false;
  race_cal_hold_us = 0U;
  race_telemetry.cal_state = state;
  race_telemetry.cal_why = why;
  race_read_restart();
}

// A measurement is over, with an answer or without: the next stop gets another (race_cal_rearm).
static void race_cal_end(uint8_t state, uint8_t why) {
  race_cal_runs += 1U;
  race_telemetry.cal_runs = race_cal_runs;
  race_cal_leave(state, why);
}

// A measurement ended without an answer: again on the next frames, until the tries are spent.
static void race_cal_again(uint8_t why) {
  if (race_cal_tries >= RACE_CAL_TRIES_MAX) {
    // how far the last try got, for whoever asks why: the bounds were the last answer's until now, which said nothing of this stop
    if (race_cur_slot != NULL) {
      int32_t per = (int32_t)race_cur_slot->period_us;
      race_telemetry.cal_lo = (uint32_t)race_cal_mod((int32_t)race_cal.origin + race_cal.lo, per);
      race_telemetry.cal_width = (uint32_t)MAX(race_cal.hi - race_cal.lo, 0);
      race_telemetry.cal_seen = race_cal.ever_stale ? 1U : 0U;
    }
    race_telemetry.cal_answer = 0U;
    race_telemetry.cal_pending = 0U;
    race_cal_end(RACE_CAL_FAILED, why);
  } else {
    race_cal_leave(RACE_CAL_NEEDED, why);
  }
}

// The receiver acts on the sender's frames again (the car left the stop): the next stop measures
// again. An echo that did not follow at one stop may at the next, and a read that is measured twice
// is known to stay where it is, or seen to move. The read in use stays until the next answer.
static void race_cal_rearm(void) {
  if (((race_cal_state == RACE_CAL_DONE) || (race_cal_state == RACE_CAL_FAILED)) && (race_cal_runs < RACE_CAL_RUNS_MAX)) {
    race_cal_state = RACE_CAL_NEEDED;
    race_cal_tries = 0U;
    race_telemetry.cal_state = RACE_CAL_NEEDED;
  }
}

// The car moved on, or openpilot stopped asking: not a try, and again on the next frames that allow it.
static void race_cal_cut_short(void) {
  race_cal_tries -= 1U;
  race_cal_leave(RACE_CAL_NEEDED, RACE_CAL_WHY_INTERRUPTED);
}

// Two places a period apart at most: how far.
static int32_t race_cal_apart(uint32_t a, uint32_t b, int32_t per) {
  int32_t apart = race_cal_mod((int32_t)a - (int32_t)b, per);
  return MIN(apart, per - apart);
}

// Whether two reads are held for alike. One with a place (timed, or none found but in the sender's frame) is its
// place; one without is its kind.
static bool race_cal_same(bool placed_a, uint8_t kind_a, uint32_t at_a, bool placed_b, uint8_t kind_b, uint32_t at_b, int32_t per) {
  bool same = (placed_a == placed_b);
  if (same) {
    if (placed_a) {
      same = race_cal_apart(at_a, at_b, per) <= RACE_CAL_SAME_US;
    } else {
      same = (kind_a == kind_b);
    }
  }
  return same;
}

// The slot's reads the bounds can hold, each taken to be within RACE_CAL_SLOT_US of where the slot has it: how many,
// and the last one found (which, and where in the bounds' own time).
static uint32_t race_cal_slots(const RaceSlot *slot, uint8_t *which, int32_t *at) {
  int32_t per = (int32_t)slot->period_us;
  uint32_t n = 0U;
  for (uint8_t k = 0U; (k < RACE_READS) && (slot->read_us[k] != 0U); k++) {
    int32_t from = race_cal.lo - RACE_CAL_SLOT_US;
    int32_t u = from + race_cal_mod(per - (int32_t)slot->read_us[k] - (int32_t)race_cal.origin - from, per);  // the read at or after there
    if (u <= (race_cal.hi + RACE_CAL_SLOT_US)) {
      n += 1U;
      *which = k;
      *at = u;
    }
  }
  return n;
}

// An answer: whether the hold follows it (the overview above).
static void race_cal_give(const RaceSlot *slot, uint8_t kind) {
  int32_t per = (int32_t)slot->period_us;
  int32_t width = race_cal.hi - race_cal.lo;
  int32_t half = width / 2;
  uint32_t lo = (uint32_t)race_cal_mod((int32_t)race_cal.origin + race_cal.lo, per);
  uint32_t at = (uint32_t)race_cal_mod((int32_t)race_cal.origin + race_cal.lo + half, per);
  bool found = (kind != RACE_READ_NONE);
  bool placed = (kind != RACE_READ_BURST);
  // how long before the sender's next frame the answer starts: a place None could not look at has that frame in it
  int32_t ahead = race_cal_mod(race_cal_phase(slot, race_track_next(&race_sender)) - (int32_t)lo, per);
  bool near = (ahead <= RACE_CAL_CHECK_US);
  // two burst answers are one read in the burst, wherever in it each was bounded
  bool moved = race_cal_last.known && (placed || (race_cal_last.kind != RACE_READ_BURST)) &&
               (race_cal_apart(at, race_cal_last.at, per) > RACE_CAL_APART_US);
  bool as_used = (race_telemetry.cal_source != RACE_CAL_SRC_NONE) &&
                 race_cal_same(placed, kind, at, race_read_timed(), race_read_kind, race_read_phase, per);
  bool measured = (race_telemetry.cal_source == RACE_CAL_SRC_MEASURED);
  bool bounded = measured && (race_cal_on == RACE_CAL_ON_BOUNDS);
  bool guess = race_cal.guess;
  bool as_last = race_cal_last.known && !(guess && race_cal_last.guess && bounded) &&
                 race_cal_same(placed, kind, at, race_cal_last.kind != RACE_READ_BURST, race_cal_last.kind, race_cal_last.at, per);
  // still what a receiver that checks every frame answers, or two answers that moved with the sender, neither the read in use
  // (fork: never for a receiver held for on a change: it has a read, and Every holds for none)
  bool every = (slot->hold_on_change == 0) &&
               (((race_read_kind == RACE_READ_EVERY) && (!found || (ahead <= RACE_CAL_STAY_US))) ||
                (near && moved && race_cal_last.near && !as_used && !race_read_every_off));
  uint8_t which = 0U;
  int32_t where = 0;
  bool on_slot = found && !(guess && bounded) && (race_cal_slots(slot, &which, &where) != 0U);
  bool first = found && !guess && measured && (race_cal_on == RACE_CAL_ON_GUESS);
  uint8_t use = every ? RACE_READ_EVERY : kind;
  bool take = every || (race_telemetry.cal_source == RACE_CAL_SRC_NONE) || as_used || as_last || on_slot || first;
  race_cal_last.known = true;
  race_cal_last.kind = kind;
  race_cal_last.at = at;
  race_cal_last.near = near;
  race_cal_last.guess = guess;
  if (take) {
    if (!guess || (as_used && bounded)) {
      race_cal_on = RACE_CAL_ON_BOUNDS;
    } else {
      race_cal_on = (as_used || as_last) ? RACE_CAL_ON_BACKED : RACE_CAL_ON_GUESS;
    }
    race_read_set(use, at, (uint32_t)half, RACE_CAL_SRC_MEASURED);
  }
  race_telemetry.cal_answer = kind + 1U;
  race_telemetry.cal_pending = take ? 0U : 1U;
  race_telemetry.cal_lo = lo;
  race_telemetry.cal_width = (uint32_t)width;
  race_telemetry.cal_seen = race_cal.ever_stale ? 1U : 0U;
  race_cal_end(RACE_CAL_DONE, RACE_CAL_WHY_NONE);
}

// An answer. Not given if a placement well away from it answered both ways (none did where the echo never stood),
// unless the answer is a read at the sender's frame: that frame ending now ahead of it and now behind is what
// makes every placement answer both ways.
static void race_cal_finish(const RaceSlot *slot, uint8_t kind, bool at_sender) {
  if (!at_sender && ((race_cal.mix_min < (race_cal.lo - RACE_CAL_MIXED_US)) || (race_cal.mix_max > (race_cal.hi + RACE_CAL_MIXED_US)))) {
    race_cal_again(RACE_CAL_WHY_INCONSISTENT);
  } else {
    race_cal_give(slot, kind);
  }
}

// 0xad: the read measured on an earlier drive, from openpilot. It places only the hold, from the first
// raced frame, and a race it is wrong for still moves it (race_read.h). A receiver may place its read
// anew at power-up, so the measurement still runs on the first frames that allow it.
void race_cal_seed(uint32_t phase_us, uint8_t kind, uint32_t half_us) {
  mpu_safety_open();
  const RaceSlot *slot = safety_race_slot();
  mpu_safety_close();
  if ((slot != NULL) && (slot->echo_addr != 0U) && !slot->probe && (kind <= RACE_READ_EVERY) && (phase_us < slot->period_us)) {
    ENTER_CRITICAL();
    race_read_set(kind, phase_us, MIN(half_us, (uint32_t)((kind == RACE_READ_NONE) ? RACE_CAL_ZONE_US : RACE_CAL_COARSE_US) / 2U), RACE_CAL_SRC_SEED);
    race_telemetry.cal_width = 2U * race_read_half;
    EXIT_CRITICAL();
  }
}

static void race_cal_reset(void) {
  (void)memset(&race_cal, 0, sizeof(race_cal));
  race_cal_state = RACE_CAL_NEEDED;
  race_cal_tries = 0U;
  race_cal_runs = 0U;
  race_cal_active = false;
  race_cal_hold_us = 0U;
  race_cal_guard = false;
  (void)memset(&race_cal_last, 0, sizeof(race_cal_last));
  race_cal_on = RACE_CAL_ON_GUESS;
}

static void race_cal_unresolved(const RaceSlot *slot);

// The guard. A frame of ours sent late is done before the sender's next unless the bus was busy
// meanwhile. The fire timer, free once it has fired, comes back at the last moment ours could
// start and still be done before the sender's next can start, and drops it if it has not: a frame
// already on the bus finishes, one still waiting never starts. Two frames with one ID that wait out the
// same busy bus start together, and with different data that is a bit error, both sent again together,
// and again: sixteen error frames until the panda is error passive, the sender's own error count up as
// far (owner's PX2G, drive 00000200, 2026-12-18: 17 bit1 errors and a transmit error count of 127, three
// times in two measurements with the read 2 ms behind the radar's frame; a PYKB the same at 1 ms). The
// guard then ran from the sender's predicted start with no allowance for one that starts ahead of it, was
// armed for a time already past whenever the sender's last frame had been kept back 0.3 ms (it does not
// fire then), and was dropped with the measurement's last placement still waiting for the bus.
static void race_cal_guard_fire(const RaceSlot *slot);

// Our frame was queued, by the measurement (race.h says so: it may have ended since).
static void race_cal_guard_arm(void) {
  if (race_cur_slot != NULL) {
    uint32_t at = race_track_earliest(&race_sender) - (uint32_t)RACE_CAL_EARLY_US - race_cal.dur - RACE_CAL_GUARD_US;
    race_cal_guard = true;
    if (race_diff(at, microsecond_timer_get()) < RACE_CAL_GUARD_AHEAD_US) {
      race_cal_guard_fire(race_cur_slot);
    } else {
      race_hw_timer_arm(RACE_TIMER_FIRE, at);
    }
  }
}

static void race_cal_guard_fire(const RaceSlot *slot) {
  if (race_cal_guard) {
    race_cal_guard = false;
    if (race_hw_pending(slot->bus, RACE_BUF_FRAME)) {
      race_hw_cancel(slot->bus, RACE_BUF_FRAME);
      if (race_cal_state == RACE_CAL_SWEEP) {
        // the placement is spoiled. Twice at one target: the bus is busy from there to the sender's
        // frame, and only what is below can still be placed
        race_cal.drops += 1U;
        if (race_cal.drops < 2U) {
          race_cal_place(race_cal.target);
        } else {
          race_cal.top = MIN(race_cal.top, race_cal.target);
          race_cal.drops = 0U;
          if (race_cal_in_rhythm() || (race_cal.stage == RACE_CAL_CONFIRM)) {
            race_cal_place(race_cal.target);  // these have the one place to put ours: again
          } else if ((race_cal.stage != RACE_CAL_SEARCH) || ((race_cal.top - race_cal.lo) <= RACE_CAL_DONE_US)) {
            race_cal_unresolved(slot);
          } else {
            race_cal_place(race_cal.lo + ((race_cal.top - race_cal.lo) / 2));
          }
        }
      }
    }
  }
}

static void race_cal_start(const RaceSlot *slot, uint32_t now) {
  (void)memset(&race_cal, 0, sizeof(race_cal));
  race_cal.origin = (uint32_t)race_cal_phase(slot, now);
  race_cal.lo = 0;
  race_cal.hi = (int32_t)slot->period_us;
  race_cal.top = race_cal.hi;
  race_cal.mix_min = 0x7FFFFFFF;
  race_cal.mix_max = -0x7FFFFFFF;
  race_cal_state = RACE_CAL_SWEEP;
  race_cal_active = true;
  race_cal_hold_us = 0U;
  race_cal_tries += 1U;
  race_telemetry.cal_state = RACE_CAL_SWEEP;
  race_telemetry.cal_tries = race_cal_tries;
  race_cal.stage = RACE_CAL_RHYTHM;
  race_cal.still_max = RACE_CAL_STILL_MIN;
  race_cal_place(0);
}

// The sender's frame (its end at now): whether ours follows it, and how long after. Ours is late
// on purpose only on a frame the mode says the receiver ignores.
static uint32_t race_cal_sender(const RaceSlot *slot, const CANPacket_t *stock, uint32_t now, uint32_t dur, bool *fire) {
  uint32_t wait_us = slot->delay_us;
  *fire = true;
  race_cal_guard = false;  // the sender's frame is here: what was queued for the last one is done, or was dropped
  if ((slot->echo_addr != 0U) && !slot->probe) {
    mpu_safety_open();
    bool idle = safety_race_idle(stock);
    mpu_safety_close();
    if (race_telemetry.cal_state == RACE_CAL_NONE) {
      race_telemetry.cal_state = race_cal_state;
    }
    if (!idle) {
      if (race_cal_state == RACE_CAL_SWEEP) {
        race_cal_cut_short();  // the receiver acts on this one: the race as it is
      }
      race_cal_rearm();
    } else if (((race_cal_state != RACE_CAL_NEEDED) && (race_cal_state != RACE_CAL_SWEEP)) ||
               !race_track_locked(&race_sender) || !race_track_locked(&race_beacon)) {
      *fire = false;  // nothing to measure, or nothing to measure against yet
    } else {
      if (race_cal_state == RACE_CAL_NEEDED) {
        race_cal_start(slot, now);
      }
      race_cal.quiet += 1U;
      if (race_cal.steps > (RACE_CAL_STEPS_MAX + 8U)) {
        race_cal_again(RACE_CAL_WHY_UNRESOLVED);
        *fire = false;
      } else if (race_cal.quiet > RACE_CAL_QUIET_MAX) {
        race_cal_cut_short();  // openpilot is not asking
        *fire = false;
      } else {
        int32_t per = (int32_t)slot->period_us;
        // how long after this frame ours should end
        int32_t back = race_cal_mod(race_cal.target - race_cal_mod(race_cal_phase(slot, now) - (int32_t)race_cal.origin, per), per);
        int32_t wait = back - (int32_t)dur - RACE_CAL_QUEUE_US;
        if (race_cal_in_rhythm()) {
          wait = 0;  // right behind the sender's frame, as in the race
        }
        race_cal.a = race_cal.target - back;
        race_cal.a_set = true;
        race_cal.dur = dur;
        // done before the sender's next frame can start: a period after this one was due (the tracker has not
        // seen this one yet), or after it started if that was sooner. One the bus kept back says nothing of the next
        uint32_t due = race_track_earliest(&race_sender);
        uint32_t from = (race_diff(now - dur, due) < 0) ? (now - dur) : due;
        int32_t done_by = race_diff(from + slot->period_us, now) - RACE_CAL_EARLY_US - RACE_CAL_TAIL_US;
        wait = MIN(wait, done_by - (int32_t)dur - RACE_CAL_QUEUE_US);
        wait_us = (uint32_t)MAX(wait, 0);
        if (!race_cal.limited) {
          race_cal.limit = 0x7FFFFFFF;
          race_cal.behind = -0x7FFFFFFF;
          race_cal.limited = true;
        }
        race_cal.limit = MIN(race_cal.limit, race_cal.a + done_by);
        race_cal.behind = MAX(race_cal.behind, race_cal.a);
      }
    }
  }
  return wait_us;
}

// Our frame left the bus.
static void race_cal_done(uint32_t sender_end, uint32_t ours_end) {
  if ((race_cal_state == RACE_CAL_SWEEP) && race_cal.a_set && (race_cur_slot != NULL)) {
    int32_t per = (int32_t)race_cur_slot->period_us;
    int32_t c = race_cal.a + race_diff(ours_end, sender_end);
    int32_t near = ((race_cal.target - race_cal.a) < (per / 2)) ? race_cal.a : (race_cal.a + per);
    race_cal.s_min = MIN(race_cal.s_min, near);
    race_cal.a_set = false;
    race_cal.a_min = MIN(race_cal.a_min, race_cal.a);
    race_cal.a_max = MAX(race_cal.a_max, race_cal.a);
    race_cal.c_min = MIN(race_cal.c_min, c);
    race_cal.c_max = MAX(race_cal.c_max, c);
    race_cal.cycles += 1U;
    race_cal.quiet = 0U;
  }
}

// No placement can bound the read closer: what that says about it.
//
// Bounds that stop where ours cannot be put ahead of the sender's next frame say nothing of the stretch up to where
// it can be put again behind that frame, so they run on to there. A read in that stretch is the one the hold is for
// (the sender's frame lands either side of it), and the one the search is worst at: the sender's frame ending now
// ahead of it and now behind, a still echo says where ours was last put, not where the read is. Bounds were taken
// to end at the last place ours fitted, 0.4 ms ahead of the radar's frame (the owner's PX2G, drive 00000200: 9135
// and 8896 for a read at 10984, the radar's frame between) or, in the simulator, 2 ms ahead of it.
//
// The receiver's read is one of the slot's (fleet, 2026-12-18: 80 of 83 answers on nine cars within 0.6 ms of one,
// the other three the answers above). So bounds too wide for an answer that hold exactly one of them have found it,
// and with none, or with a receiver that has no read, the bounds are the place to hold for.
static void race_cal_unresolved(const RaceSlot *slot) {
  int32_t per = (int32_t)slot->period_us;
  int32_t reach = race_cal.behind + per + RACE_CAL_REACH_US;  // where ours can be put again, behind the sender's next frame
  // the bounds end where ours cannot be put, or start where it cannot be put behind the sender's frame
  bool above = (race_cal.hi >= (race_cal.limit - RACE_CAL_MIXED_US)) && (race_cal.hi <= reach) && ((reach - race_cal.lo) < per);
  bool at_sender = above || (race_cal_mod(race_cal.lo - race_cal.behind + RACE_CAL_JITTER_US, per) <= (RACE_CAL_JITTER_US + RACE_CAL_REACH_US));
  if (above) {
    race_cal.hi = reach;
    // and from there into the beacon's burst is through it: ours cannot be put there either
    int32_t end = race_cal_mod((int32_t)race_cal.origin + race_cal.hi + RACE_CAL_BURST_LEAD_US, per) - RACE_CAL_BURST_LEAD_US;
    if (end < RACE_CAL_BURST_MAX_US) {
      race_cal.hi += RACE_CAL_BURST_MAX_US - end;
    }
  }
  int32_t width = race_cal.hi - race_cal.lo;
  // where the bounds start against the beacon's start, from just before it
  int32_t from = race_cal_mod((int32_t)race_cal.origin + race_cal.lo + RACE_CAL_BURST_LEAD_US, per) - RACE_CAL_BURST_LEAD_US;
  uint8_t which = 0U;
  int32_t at = 0;
  uint32_t reads = race_cal_slots(slot, &which, &at);
  // one read in them is that read, unless they are too wide to say so. The burst's is where the hold is anyway
  bool one = (reads == 1U) && (width < per) && ((which == 0U) || (width <= RACE_CAL_ZONE_US));
  if (!above && ((from + width) <= RACE_CAL_BURST_MAX_US)) {
    race_cal_finish(slot, RACE_READ_BURST, false);  // behind the beacon, where its burst keeps our frame out
  } else if (!above && (width <= RACE_CAL_COARSE_US) && race_cal.ever_stale) {
    race_cal_finish(slot, RACE_READ_TIMED, false);
  } else if (one) {
    if (which != 0U) {
      race_cal.guess = true;
      race_cal.lo = at - (RACE_CAL_SLOT_US / 2);
      race_cal.hi = at + (RACE_CAL_SLOT_US / 2);
    }
    race_cal_finish(slot, (which == 0U) ? RACE_READ_BURST : RACE_READ_TIMED, at_sender);
  } else if ((reads == 0U) && (width <= RACE_CAL_ZONE_US) && (at_sender || !race_cal.ever_stale)) {
    race_cal_finish(slot, RACE_READ_NONE, at_sender);  // it followed ours everywhere but there, or stood still only there
  } else {
    race_cal_again(RACE_CAL_WHY_UNRESOLVED);
  }
}

// A placement's echoes are in: bound the read, and place the next. The echoes cannot be matched to
// single frames, so each bound is the one that holds whichever of the placement's frames they
// answer: a read between the sender's frame and ours is before the last of ours and after the
// first of the sender's; a read not between them, with the sender's frame below the bounds, is
// after the first of ours.
static void race_cal_judge(const RaceSlot *slot) {
  uint32_t n = race_cal.fresh + race_cal.stale + race_cal.other;
  uint8_t out = RACE_CAL_OUT_MIXED;
  // what is left to place a frame in: the bounds, up to where the bus is busy
  int32_t span = MIN(race_cal.hi, race_cal.top) - race_cal.lo;
  // the sender's frame was below the bounds: a read the echo did not lose to is past ours. In every cycle, however
  // far apart the bus had it land (a PW67's bus keeps the radar's frame back 0.9 ms one cycle in ten, and with the
  // spread alone asked for, a third of its measurements ran out of placements with the read nowhere near that frame:
  // sim), or its earliest, when it landed no further apart than what is left unlooked at behind it anyway
  bool below = (race_cal.a_max <= (race_cal.lo + RACE_CAL_BAND_US)) ||
               ((race_cal.a_min <= (race_cal.lo + RACE_CAL_BAND_US)) && ((race_cal.a_max - race_cal.a_min) <= RACE_CAL_JITTER_US));
  race_cal.drops = 0U;
  if (race_cal.stale == n) {
    out = RACE_CAL_OUT_STALE;
  } else if (race_cal.stale <= RACE_CAL_FRESH_MAX) {
    out = RACE_CAL_OUT_FRESH;
  } else {
    // some of each: ours ends about where the read is, or the sender's frame does
  }
  if ((race_cal.flip != 0U) && (out != RACE_CAL_OUT_MIXED) && (race_cal.prev != RACE_CAL_OUT_MIXED) &&
      (race_cal.prev != RACE_CAL_OUT_NONE) && (out != race_cal.prev)) {
    race_telemetry.cal_lag = (uint8_t)MAX((uint32_t)race_telemetry.cal_lag, MIN(race_cal.flip, 0xFFU));
  }

  if ((race_cal.other * 2U) > n) {
    race_cal.noise += 1U;
    if (race_cal.noise >= 3U) {
      race_cal_again(RACE_CAL_WHY_NO_ECHO);
    } else {
      race_cal_place(race_cal.target);
    }
  } else if (race_cal.stage == RACE_CAL_CONFIRM) {
    if (out == RACE_CAL_OUT_FRESH) {
      // the read is not behind the sender's next frame, which is the one ours was just put behind: the still
      // echo was a read between the sender's frame and ours
      race_cal.hi = MIN(race_cal.hi, race_cal.s_min);
      race_cal.sure = true;
      race_cal.stage = RACE_CAL_SEARCH;
      race_cal_place(race_cal.again);
    } else {
      race_cal_again(RACE_CAL_WHY_INCONSISTENT);  // it is at the sender's frame: from the start, where the rhythm looks there
    }
  } else if ((race_cal.stage == RACE_CAL_SEARCH) && (out != RACE_CAL_OUT_FRESH) && !race_cal.sure &&
             ((race_cal.a_max + (int32_t)slot->period_us + RACE_CAL_DOUBT_US) < race_cal.hi)) {
    // a read from the sender's next frame's end up finds that frame wherever ours is: not this placement's to say
    race_cal.again = race_cal.target;
    race_cal.stage = RACE_CAL_CONFIRM;
    race_cal_place(race_cal.hi);
  } else if (race_cal.stage == RACE_CAL_SEARCH) {
    bool bounded = true;
    race_cal.sure = false;
    if ((out == RACE_CAL_OUT_MIXED) && (race_cal.c_max >= race_cal.c_min)) {
      race_cal.mix_min = MIN(race_cal.mix_min, race_cal.c_min);
      race_cal.mix_max = MAX(race_cal.mix_max, race_cal.c_max);
    }
    if (out == RACE_CAL_OUT_FRESH) {
      race_cal_followed(slot);
    }
    if (out != RACE_CAL_OUT_FRESH) {
      race_cal.ever_stale = true;
      // from the sender's frame's earliest end, which the bounds' own start (where that frame ended when the
      // measurement began, not a place any echo has ruled out) is after once the sender has drifted earlier
      race_cal.lo = race_cal.lo_set ? MAX(race_cal.lo, race_cal.a_min) : MIN(race_cal.lo, race_cal.a_min);
      race_cal.hi = MIN(race_cal.hi, race_cal.c_max);
    } else if (below) {
      race_cal.lo = MAX(race_cal.lo, race_cal.c_min);
      race_cal.lo_set = true;
    } else if (race_cal.c_min >= race_cal.hi) {
      race_cal.hi = MIN(race_cal.hi, race_cal.a_max);
    } else {
      bounded = false;  // the read is on one side of both frames or the other
    }
    if (race_cal.c_min > (race_cal.target + RACE_CAL_BLOCK_US)) {
      race_cal.top = MIN(race_cal.top, race_cal.target);
      bounded = true;
    }
    if (race_cal.top <= race_cal.lo) {
      race_cal.top = race_cal.hi;  // the read is past that busy stretch
    }
    int32_t left = race_cal.hi - race_cal.lo;
    int32_t open = MIN(race_cal.hi, race_cal.top) - race_cal.lo;
    if (bounded) {
      race_cal.stuck = ((open * 4) > (span * 3)) ? (race_cal.stuck + 1U) : 0U;
    }
    if (left <= 0) {
      race_cal_again(RACE_CAL_WHY_INCONSISTENT);
    } else if (left <= RACE_CAL_DONE_US) {
      race_cal.stage = RACE_CAL_VERIFY_LO;
      race_cal_place(race_cal.lo - RACE_CAL_VERIFY_US);
    } else if ((race_cal.stuck >= 2U) || (race_cal.steps >= RACE_CAL_STEPS_MAX) || (open <= RACE_CAL_DONE_US)) {
      race_cal_unresolved(slot);
    } else {
      race_cal_place(race_cal.lo + (open / 2));
    }
  } else if (race_cal.stage == RACE_CAL_VERIFY_LO) {
    // ours done before the read: the echo follows it, every time. One that stood still at all with ours done
    // ahead of the bounds is no read there: where the sender's frame ends now ahead of the read and now behind,
    // the echo does both wherever ours is put, and the search before this was led by it (sim: answers 2.5 and
    // 7.9 ms from a read 0.4 ms behind the radar's frame, each passing for stale above and not stale below)
    if ((out != RACE_CAL_OUT_FRESH) && (race_cal.c_max < race_cal.lo)) {
      race_cal_again(RACE_CAL_WHY_INCONSISTENT);
    } else {
      race_cal.stage = RACE_CAL_VERIFY_HI;
      race_cal_place(race_cal.hi + RACE_CAL_VERIFY_US);
    }
  } else {
    // ours done after the read, the sender's frame before it: the echo stands still
    bool placed = (race_cal.c_min >= race_cal.hi) && below;
    if (!placed) {
      race_cal_unresolved(slot);  // ours cannot end past the bounds: they end at the sender's frame
    } else if (out == RACE_CAL_OUT_STALE) {
      race_cal_finish(slot, RACE_READ_TIMED, false);
    } else if ((out == RACE_CAL_OUT_MIXED) && (race_cal.a_max > (race_cal.lo - RACE_CAL_DONE_US))) {
      race_cal_unresolved(slot);  // the sender's frame ended in the bounds some of the time: a read right behind it
    } else {
      race_cal_again(RACE_CAL_WHY_INCONSISTENT);
    }
  }
  race_cal.prev = out;
}

// The rhythm's frames are in. The echo followed ours: how often it is renewed says how long it must
// stand before it counts as still, and the search starts. It did not: once more with the hold, for
// a read right behind the sender's frame, and then it does not follow at all.
static void race_cal_rhythm(const RaceSlot *slot) {
  if (race_cal.moves >= RACE_CAL_RHYTHM_MOVES) {
    uint32_t renew = (race_cal.frames + race_cal.moves - 1U) / race_cal.moves;  // frames from one move to the next, rounded up
    race_cal.still_max = MAX(2U * renew, RACE_CAL_STILL_MIN);
    race_telemetry.cal_renew = (uint8_t)MIN(renew, 0xFFU);
    race_cal_followed(slot);
    race_cal.stage = RACE_CAL_SEARCH;
    race_cal_hold_us = 0U;
    race_cal_place(race_cal.hi / 2);
  } else if (race_cal.stage == RACE_CAL_RHYTHM) {
    race_cal.stage = RACE_CAL_RHYTHM_HOLD;
    race_cal_hold_us = RACE_CAL_HOLD_US;
    race_cal_place(0);
  } else {
    race_cal_again(RACE_CAL_WHY_NO_ECHO);
  }
}

// The receiver's echo frame.
static void race_cal_echo(const RaceSlot *slot, const CANPacket_t *echo) {
  if (race_cal_state == RACE_CAL_SWEEP) {
    uint8_t value = echo->data[slot->echo_byte & 0x7U];
    bool moved = race_cal.echo_known && (value != race_cal.echo_prev);
    uint8_t kind = RACE_CAL_OUT_STALE;
    bool answer = true;
    if (moved) {
      kind = race_read_ours(echo, RACE_READ_RECENT) ? RACE_CAL_OUT_FRESH : RACE_CAL_OUT_NONE;
      race_cal.still = 0U;
    } else {
      // the receiver need not renew its echo in every frame: only this many unmoved say it stands still
      race_cal.still += 1U;
      answer = race_cal.still >= race_cal.still_max;
      if (answer) {
        race_cal.still = 0U;
      }
    }
    bool known = race_cal.echo_known;
    bool rhythm = race_cal_in_rhythm();
    race_cal.echo_prev = value;
    race_cal.echo_known = true;
    if (rhythm) {
      if (known && (race_cal.cycles >= RACE_CAL_SETTLE)) {
        race_cal.frames += 1U;
        if (kind == RACE_CAL_OUT_FRESH) {
          race_cal.moves += 1U;
        }
        if (race_cal.frames >= RACE_CAL_RHYTHM_N) {
          race_cal_rhythm(slot);
        }
      }
    } else if (known && answer && (race_cal.cycles > 0U)) {
      // the first echo that answers the placement the other way: how far it trails (race_cal_judge)
      if ((race_cal.flip == 0U) && (kind != RACE_CAL_OUT_NONE) && (kind != race_cal.prev)) {
        race_cal.flip = race_cal.cycles;
      }
      uint32_t settle = race_cal.still_max + 2U;  // a slow echo trails a placement that much longer
      if (settle < RACE_CAL_SETTLE) {
        settle = RACE_CAL_SETTLE;
      }
      if (race_cal.cycles >= settle) {
        if (kind == RACE_CAL_OUT_FRESH) {
          race_cal.fresh += 1U;
        } else if (kind == RACE_CAL_OUT_STALE) {
          race_cal.stale += 1U;
        } else {
          race_cal.other += 1U;
        }
        // the search asks only whether the echo follows ours: that many still say it does not
        bool decided = (race_cal.stage == RACE_CAL_SEARCH) && (race_cal.stale > RACE_CAL_FRESH_MAX);
        if (decided || ((race_cal.fresh + race_cal.stale + race_cal.other) >= RACE_CAL_JUDGE)) {
          race_cal_judge(slot);
        }
      }
    } else {
      // not an answer yet
    }
  }
}

#endif  // BOARD_DRIVERS_RACE_CAL_H
