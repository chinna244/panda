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
// (race_bus_hold.h): no hold. A receiver openpilot says is one (the seed) stays one while its answers are there.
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
// Every stop measures again, up to RACE_CAL_RUNS_MAX: the read in use stays until the next answer.
// openpilot keeps the answer for the car's next drives (request 0xad, race_cal_seed), and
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
#define RACE_CAL_TAIL_US 150      // our frame is aimed to end at least this long before the sender's next starts
#define RACE_CAL_GUARD_US 30U     // and one that could not be done this long before it is dropped
#define RACE_CAL_NEAR_US 900      // bounds that end this close to the sender's frame are the place ours cannot go
#define RACE_CAL_BURST_LEAD_US 600  // the beacon's burst: from this long before its start
#define RACE_CAL_BURST_MAX_US 4500  // to this long after it
#define RACE_CAL_STEPS_MAX 32U    // placements before a measurement gives up
#define RACE_CAL_TRIES_MAX 3U     // measurements before the mode gives up
#define RACE_CAL_QUIET_MAX 25U    // sender frames with none of ours before a measurement stops
#define RACE_CAL_CHECK_US 6500    // an answer this close before the sender's next frame may be a check, not a read: 5 ms and the bounds
#define RACE_CAL_APART_US 2500    // and two answers this far apart are not one read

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
} RaceCal;
static RaceCal race_cal;

static bool race_cal_in_rhythm(void) {
  return (race_cal.stage == RACE_CAL_RHYTHM) || (race_cal.stage == RACE_CAL_RHYTHM_HOLD);
}

// The echo followed ours: the sender's next frame, the earliest it ended, is past the read. (Ours below the
// bounds says so of the read a period on, which is no bound here.)
static void race_cal_followed(const RaceSlot *slot) {
  if (race_cal.c_min >= race_cal.lo) {
    race_cal.hi = MIN(race_cal.hi, race_cal.a_min + (int32_t)slot->period_us);
  }
}
static uint8_t race_cal_state = RACE_CAL_NEEDED;
static uint8_t race_cal_tries = 0U;
static uint8_t race_cal_runs = 0U;   // measurements ended under this mode, with an answer or without
static bool race_cal_guard = false;  // the fire timer is armed for the drop, not for a fire
// The last answer under this mode.
typedef struct {
  uint32_t at;   // its place after the beacon's start,
  bool timed;
  bool near;     // and whether that was just ahead of the sender's next frame
} RaceCalLast;
static RaceCalLast race_cal_last;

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
  race_cal.steps += 1U;
  race_telemetry.cal_steps = (uint16_t)MIN(race_cal.steps, 0xFFFFU);
}

static void race_cal_leave(uint8_t state, uint8_t why) {
  race_cal_state = state;
  race_cal_active = false;
  race_cal_hold_us = 0U;
  race_cal_guard = false;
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

static void race_cal_give(const RaceSlot *slot, uint8_t kind) {
  int32_t per = (int32_t)slot->period_us;
  int32_t width = race_cal.hi - race_cal.lo;
  int32_t half = width / 2;
  uint32_t at = (uint32_t)race_cal_mod((int32_t)race_cal.origin + race_cal.lo + half, per);
  uint8_t use = kind;
  if (kind != RACE_READ_NONE) {
    bool timed = (kind == RACE_READ_TIMED);
    // how long before the sender's next frame the answer is
    int32_t ahead = race_cal_mod(race_cal_phase(slot, race_track_next(&race_sender)) - (int32_t)at, per);
    bool near = ahead <= RACE_CAL_CHECK_US;
    int32_t apart = race_cal_mod((int32_t)at - (int32_t)race_cal_last.at, per);
    apart = MIN(apart, per - apart);
    // two burst answers are one read in the burst, wherever in it each was bounded
    bool moved = (timed || race_cal_last.timed) && (apart > RACE_CAL_APART_US);  // near is not set before the first
    if (near && !race_read_every_off && ((race_read_kind == RACE_READ_EVERY) || (moved && race_cal_last.near))) {
      use = RACE_READ_EVERY;
    }
    race_cal_last.at = at;
    race_cal_last.timed = timed;
    race_cal_last.near = near;
  }
  race_read_set(use, at, (uint32_t)half, RACE_CAL_SRC_MEASURED);
  race_telemetry.cal_lo = (uint32_t)race_cal_mod((int32_t)race_cal.origin + race_cal.lo, per);
  race_telemetry.cal_width = (uint32_t)width;
  race_telemetry.cal_seen = race_cal.ever_stale ? 1U : 0U;
  race_cal_end(RACE_CAL_DONE, RACE_CAL_WHY_NONE);
}

// An answer. Not given if a placement well away from it answered both ways (none did where the echo never stood).
static void race_cal_finish(const RaceSlot *slot, uint8_t kind) {
  if ((race_cal.mix_min < (race_cal.lo - RACE_CAL_MIXED_US)) || (race_cal.mix_max > (race_cal.hi + RACE_CAL_MIXED_US))) {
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
    race_read_set(kind, phase_us, MIN(half_us, (uint32_t)((kind == RACE_READ_NONE) ? RACE_CAL_NEAR_US : RACE_CAL_COARSE_US) / 2U), RACE_CAL_SRC_SEED);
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
}

static void race_cal_unresolved(const RaceSlot *slot);

// The guard. A frame of ours sent late is done before the sender's next unless the bus was busy
// meanwhile. The fire timer, free once it has fired, comes back at the last moment ours could
// start and still be done before the sender's next can start, and drops it if it has not: a frame
// already on the bus finishes, one still waiting never starts.
static void race_cal_guard_arm(void) {
  if (race_cal_active) {
    race_cal_guard = true;
    race_hw_timer_arm(RACE_TIMER_FIRE, race_track_next(&race_sender) - race_track_slack(&race_sender) -
                                       race_cal.dur - RACE_CAL_GUARD_US);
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
  uint32_t wait_us = race_probe.active ? race_probe.delay_us : slot->delay_us;
  *fire = true;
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
      race_cal_guard = false;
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
        // done before the sender's next frame starts
        wait = MIN(wait, per - RACE_CAL_TAIL_US - (2 * (int32_t)dur) - RACE_CAL_QUEUE_US);
        wait_us = (uint32_t)MAX(wait, 0);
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
static void race_cal_unresolved(const RaceSlot *slot) {
  int32_t per = (int32_t)slot->period_us;
  int32_t width = race_cal.hi - race_cal.lo;
  // where the bounds start against the beacon's start, from just before it
  int32_t from = race_cal_mod((int32_t)race_cal.origin + race_cal.lo + RACE_CAL_BURST_LEAD_US, per) - RACE_CAL_BURST_LEAD_US;
  if ((from + width) <= RACE_CAL_BURST_MAX_US) {
    race_cal_finish(slot, RACE_READ_BURST);  // behind the beacon, where its burst keeps our frame out
  } else if ((width <= RACE_CAL_COARSE_US) && race_cal.ever_stale) {
    race_cal_finish(slot, RACE_READ_TIMED);
  } else if ((width <= RACE_CAL_NEAR_US) && !race_cal.ever_stale) {
    race_cal_finish(slot, RACE_READ_NONE);  // it followed ours everywhere but in the sender's own frame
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
  // the sender's frame was below the bounds: a read the echo did not lose to is past ours
  bool below = (race_cal.a_min <= (race_cal.lo + RACE_CAL_BAND_US)) && ((race_cal.a_max - race_cal.a_min) <= RACE_CAL_JITTER_US);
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
      race_cal.lo = MAX(race_cal.lo, race_cal.a_min);
      race_cal.hi = MIN(race_cal.hi, race_cal.c_max);
    } else if (below) {
      race_cal.lo = MAX(race_cal.lo, race_cal.c_min);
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
    // ours done before the read: the echo follows it
    if ((out == RACE_CAL_OUT_STALE) && (race_cal.c_max < race_cal.lo)) {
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
    } else if (out != RACE_CAL_OUT_FRESH) {
      race_cal_finish(slot, RACE_READ_TIMED);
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
      kind = race_read_ours(echo) ? RACE_CAL_OUT_FRESH : RACE_CAL_OUT_NONE;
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
