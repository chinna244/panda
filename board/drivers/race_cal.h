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
// put, so the receiver checks every frame as it arrives, or its read is in the one place ours
// cannot go: the sender's own frame. cal_lo and cal_width say where that was, for the log: the
// sender drifts against the receiver and starts each drive somewhere else, so another drive looks there.
//
// Our frame has the sender's ID, so the two must never start together: one sent late that is
// still waiting for the bus as the sender's next frame comes due is dropped (the guard).
//
// The read is never taken on trust: two last placements, one either side, must agree with it.
// And an echo that never once followed ours proves nothing (a read right behind the sender's
// frame loses to it wherever ours is put, but so does a receiver whose echo is dead): the answer
// then stands only if the echo follows ours once the hold keeps the sender's frame back past the
// read, which is the hold doing its job.
// openpilot keeps the answer for the car's next drives (request 0xad, race_cal_seed), and
// race_read.h still watches every race for a read that is not where this put it.

#define RACE_CAL_SETTLE 8U        // sender frames after a placement before its echo is judged
#define RACE_CAL_JUDGE 6U         // answers judged for a placement: the echo moving, or standing still this long
#define RACE_CAL_STILL 6U         // echo frames. A PX2G renews its echo every 50 ms, in every second or third frame,
                                  // and a request that turns around between two of those shows the same value twice
#define RACE_CAL_FRESH_MAX 1U     // of those answers, the most that may be still while the echo follows ours
#define RACE_CAL_DONE_US 120      // the read is placed once bounded this closely
#define RACE_CAL_COARSE_US 600    // and as closely as this will do when no placement can do better
#define RACE_CAL_VERIFY_US 150    // the last two placements end this far either side of the bounds
#define RACE_CAL_BAND_US 40       // the sender's frame may end this far into the bounds and still count as below them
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

#define RACE_CAL_OUT_NONE 0U
#define RACE_CAL_OUT_FRESH 1U   // the echo followed ours: the read is not between the sender's frame and ours
#define RACE_CAL_OUT_STALE 2U   // it stood still: the read is between them
#define RACE_CAL_OUT_MIXED 3U

#define RACE_CAL_SEARCH 0U
#define RACE_CAL_VERIFY_LO 1U
#define RACE_CAL_VERIFY_HI 2U
#define RACE_CAL_VERIFY_HOLD 3U
#define RACE_CAL_HOLD_US 1000U    // the check's hold: the sender's frame kept back this long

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
  int32_t c_min;    // and ours
  int32_t c_max;
  uint32_t cycles;  // frames of ours done this placement
  uint32_t quiet;   // sender frames since the last one
  uint32_t fresh;   // echoes judged this placement, by kind
  uint32_t stale;
  uint32_t other;   // moved, but to nothing of ours
  uint8_t echo_prev;
  bool echo_known;
  uint32_t still;   // echo frames since it last moved, up to an answer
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
  bool ever_fresh;
  uint8_t kind;     // the answer the hold's check is for
} RaceCal;
static RaceCal race_cal;
static uint8_t race_cal_state = RACE_CAL_NEEDED;
static uint8_t race_cal_tries = 0U;
static bool race_cal_guard = false;  // the fire timer is armed for the drop, not for a fire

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
  race_cal.cycles = 0U;
  race_cal.fresh = 0U;
  race_cal.stale = 0U;
  race_cal.other = 0U;
  race_cal.still = 0U;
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

// A measurement ended without an answer: again on the next frames, or not at all under this mode.
static void race_cal_again(uint8_t why) {
  bool over = (race_cal_tries >= RACE_CAL_TRIES_MAX) || (why == RACE_CAL_WHY_NO_ECHO);
  race_cal_leave(over ? RACE_CAL_FAILED : RACE_CAL_NEEDED, why);
}

// The car moved on, or openpilot stopped asking: not a try, and again on the next frames that allow it.
static void race_cal_cut_short(void) {
  race_cal_tries -= 1U;
  race_cal_leave(RACE_CAL_NEEDED, RACE_CAL_WHY_INTERRUPTED);
}

static void race_cal_finish(const RaceSlot *slot, uint8_t kind) {
  int32_t per = (int32_t)slot->period_us;
  int32_t width = race_cal.hi - race_cal.lo;
  int32_t half = width / 2;
  race_read_set(kind, (uint32_t)race_cal_mod((int32_t)race_cal.origin + race_cal.lo + half, per), (uint32_t)half, RACE_CAL_SRC_MEASURED);
  race_telemetry.cal_lo = (uint32_t)race_cal_mod((int32_t)race_cal.origin + race_cal.lo, per);
  race_telemetry.cal_width = (uint32_t)width;
  race_telemetry.cal_seen = race_cal.ever_stale ? 1U : 0U;
  race_cal_leave(RACE_CAL_DONE, RACE_CAL_WHY_NONE);
}

// The answer, once the echo has been seen to follow ours: else first the hold's check.
static void race_cal_conclude(const RaceSlot *slot, uint8_t kind) {
  if (race_cal.ever_fresh || (kind == RACE_READ_NONE)) {
    race_cal_finish(slot, kind);
  } else {
    race_cal.kind = kind;
    race_cal.stage = RACE_CAL_VERIFY_HOLD;
    race_cal_hold_us = RACE_CAL_HOLD_US;
    race_cal_place(race_cal.lo);  // ours right behind the sender's frame, as in the race
  }
}

// 0xad: the read measured on an earlier drive, from openpilot. It places only the hold, from the first
// raced frame, and a race it is wrong for still moves it (race_read.h). A receiver may place its read
// anew at power-up, so the measurement still runs on the first frames that allow it.
void race_cal_seed(uint32_t phase_us, uint8_t kind, uint32_t half_us) {
  mpu_safety_open();
  const RaceSlot *slot = safety_race_slot();
  mpu_safety_close();
  if ((slot != NULL) && (slot->echo_addr != 0U) && !slot->probe && (kind <= RACE_READ_NONE) && (phase_us < slot->period_us)) {
    ENTER_CRITICAL();
    race_read_set(kind, phase_us, MIN(half_us, (uint32_t)RACE_CAL_COARSE_US / 2U), RACE_CAL_SRC_SEED);
    race_telemetry.cal_width = 2U * race_read_half;
    EXIT_CRITICAL();
  }
}

static void race_cal_reset(void) {
  (void)memset(&race_cal, 0, sizeof(race_cal));
  race_cal_state = RACE_CAL_NEEDED;
  race_cal_tries = 0U;
  race_cal_active = false;
  race_cal_hold_us = 0U;
  race_cal_guard = false;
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
          if ((race_cal.stage != RACE_CAL_SEARCH) || ((race_cal.top - race_cal.lo) <= RACE_CAL_DONE_US)) {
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
  race_cal_state = RACE_CAL_SWEEP;
  race_cal_active = true;
  race_cal_hold_us = 0U;
  race_cal_tries += 1U;
  race_telemetry.cal_state = RACE_CAL_SWEEP;
  race_telemetry.cal_tries = race_cal_tries;
  race_cal_place(race_cal.hi / 2);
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
        if (race_cal.stage == RACE_CAL_VERIFY_HOLD) {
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
  if ((race_cal_state == RACE_CAL_SWEEP) && race_cal.a_set) {
    int32_t c = race_cal.a + race_diff(ours_end, sender_end);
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
  if (race_cal.stage == RACE_CAL_VERIFY_HOLD) {
    race_cal_again(RACE_CAL_WHY_NO_ECHO);
  } else if ((from + width) <= RACE_CAL_BURST_MAX_US) {
    race_cal_conclude(slot, RACE_READ_BURST);  // behind the beacon, where its burst keeps our frame out
  } else if ((width <= RACE_CAL_COARSE_US) && race_cal.ever_stale) {
    race_cal_conclude(slot, RACE_READ_TIMED);
  } else if ((width <= RACE_CAL_NEAR_US) && !race_cal.ever_stale) {
    race_cal_conclude(slot, RACE_READ_NONE);  // it followed ours everywhere but in the sender's own frame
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

  if (out == RACE_CAL_OUT_FRESH) {
    race_cal.ever_fresh = true;
  }
  if ((race_cal.other * 2U) > n) {
    race_cal.noise += 1U;
    if (race_cal.noise >= 3U) {
      race_cal_again(RACE_CAL_WHY_NO_ECHO);
    } else {
      race_cal_place(race_cal.target);
    }
  } else if (race_cal.stage == RACE_CAL_SEARCH) {
    bool bounded = true;
    if (out != RACE_CAL_OUT_FRESH) {
      race_cal.ever_stale = true;
      race_cal.lo = MAX(race_cal.lo, race_cal.a_min);
      race_cal.hi = MIN(race_cal.hi, race_cal.c_max);
    } else if (race_cal.a_max <= (race_cal.lo + RACE_CAL_BAND_US)) {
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
  } else if (race_cal.stage == RACE_CAL_VERIFY_HOLD) {
    // the sender's frame kept back past the read: the echo follows ours, or it follows nothing
    if (out == RACE_CAL_OUT_FRESH) {
      race_cal_finish(slot, race_cal.kind);
    } else {
      race_cal_again(RACE_CAL_WHY_NO_ECHO);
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
    bool placed = (race_cal.c_min >= race_cal.hi) && (race_cal.a_max <= (race_cal.lo + RACE_CAL_BAND_US));
    if (!placed) {
      race_cal_unresolved(slot);  // ours cannot end past the bounds: they end at the sender's frame
    } else if (out != RACE_CAL_OUT_FRESH) {
      race_cal_conclude(slot, RACE_READ_TIMED);
    } else {
      race_cal_again(RACE_CAL_WHY_INCONSISTENT);
    }
  }
  race_cal.prev = out;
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
      answer = race_cal.still >= RACE_CAL_STILL;
      if (answer) {
        race_cal.still = 0U;
      }
    }
    bool known = race_cal.echo_known;
    race_cal.echo_prev = value;
    race_cal.echo_known = true;
    if (known && answer && (race_cal.cycles > 0U)) {
      // the first echo that answers the placement the other way: how far it trails (race_cal_judge)
      if ((race_cal.flip == 0U) && (kind != RACE_CAL_OUT_NONE) && (kind != race_cal.prev)) {
        race_cal.flip = race_cal.cycles;
      }
      if (race_cal.cycles >= RACE_CAL_SETTLE) {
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
    }
  }
}

#endif  // BOARD_DRIVERS_RACE_CAL_H
