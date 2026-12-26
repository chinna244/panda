#ifndef BOARD_DRIVERS_RACE_READ_H
#define BOARD_DRIVERS_RACE_READ_H

// Part of the race slot driver (board/drivers/race.h).

#include "board/drivers/race_declarations.h"
#include "board/drivers/race_timing.h"
#include "board/drivers/race_bus_hold.h"

// Finding the receiver's read from a race that is being lost (slot echo_addr and read_us): the
// backstop to measuring it beforehand (race_cal.h), for a receiver that was never measured or
// whose read is not where it was. The receiver reads once a period, at one of the slot's read_us
// before its beacon. A read that falls after the sender's frame and before ours finds the
// sender's frame, a repeat, and keeps the last value: its echo then shows none of our recent
// frames. Each cycle records which of the slot's reads fell in that gap. When the echo has been
// stale for a while and exactly one read was in the gap through the cycles it reports on, that is
// the receiver's read, and the hold moves to it (race_hold_plan). A steady command gives no stale
// echo and needs none found.
//
// One stale echo is enough for the other thing a race can lose by: the read where the hold has it, but some cycles
// later than that (race_bus_hold.h RACE_READ_OVER_LATE_US). Of the cycles the echo reports on, one then had the
// sender's frame just after the read, and none had it and ours either side of the read, which loses to a read on time
// (a race's first cycles, before there is a hold).

#define RACE_READ_RING 16U     // cycles kept, and how long a race runs before its echo is judged
#define RACE_READ_RECENT 8U    // the echo may show any of our frames this far back
#define RACE_READ_LAG_MIN 1U   // the echo reports on the cycles from this old
#define RACE_READ_LAG_MAX 6U   // to this old,
#define RACE_READ_LAG_NEED 4U  // and a read explains it when it was in the gap in this many of them
#define RACE_MISS_AGES 5U      // an echo with none of our last this many frames: the receiver is behind
#define RACE_READ_STALE 6U     // stale echoes in a row before the read is moved

typedef struct {
  CANPacket_t sent;
  uint8_t inside;  // bit k: read k fell after the sender's frame and before ours
  bool behind;     // the sender's frame ended just after the timed read in use: taken, if the read was that late
  bool across;     // it and ours ended either side of that read: taken by a read on time
} RaceCycle;

static RaceCycle race_cycles[RACE_READ_RING];
static uint32_t race_cycle_head = 0U;   // the newest cycle
static uint32_t race_cycle_count = 0U;  // cycles in a row with a frame of ours
static uint32_t race_read_stale = 0U;   // stale echoes in a row
static bool race_read_every_off = false;  // a race was lost under Every: not that again under this mode
static uint32_t race_read_votes[RACE_READS];  // of those, the ones each read explains

static void race_read_restart(void) {
  race_sure_reset();
  race_cycle_count = 0U;
  race_read_stale = 0U;
  (void)memset(race_read_votes, 0, sizeof(race_read_votes));
}

static void race_read_reset(void) {
  (void)memset(race_cycles, 0, sizeof(race_cycles));
  race_cycle_head = 0U;
  race_read_kind = RACE_READ_BURST;
  race_read_phase = 0U;
  race_read_half = 0U;
  race_read_every_off = false;
  race_miss_age = RACE_MISS_KEEP;
  race_echo_age = 0U;
  race_hold_load = 0U;
  race_read_late = false;
  race_read_restart();
}

// Whether the receiver's echo shows one of our last frames.
static bool race_read_ours(const CANPacket_t *echo, uint32_t recent) {
  bool taken = false;
  mpu_safety_open();
  for (uint32_t i = 0U; i < recent; i++) {
    if (safety_race_echo(echo, &race_cycles[(race_cycle_head + RACE_READ_RING - i) % RACE_READ_RING].sent)) {
      taken = true;
    }
  }
  mpu_safety_close();
  return taken;
}

// Whether the hold is already timed to the slot's read k (0: the one inside the burst).
static bool race_read_is(const RaceSlot *slot, uint8_t k) {
  bool is = !race_read_timed() && (race_read_kind != RACE_READ_EVERY);
  if (k != 0U) {
    // with read_alt_us, on that read or on the other of the two
    int32_t off = race_diff(race_read_phase, race_nearest_read(slot, slot->period_us - slot->read_us[k], race_read_phase));
    is = (race_read_kind == RACE_READ_TIMED) && (off < (int32_t)RACE_READ_OVER_US) && (off > -(int32_t)RACE_READ_OVER_US);
  }
  return is;
}

// fork: what the receiver may have (race_bus_hold.h, hold_on_change). At a frame of ours queued: that one too, and it is not known
// to have been read until race_sure_done says so.
static void race_sure_sent(const RaceSlot *slot, const CANPacket_t *sent) {
  if (slot->hold_on_change != 0) {
    int32_t value = slot->value(sent);
    race_last = value;
    race_want_sent = race_want;
    race_may_lo = race_may_known ? MIN(race_may_lo, value) : value;
    race_may_hi = race_may_known ? MAX(race_may_hi, value) : value;
    race_new_lo = race_may_known ? MIN(race_new_lo, value) : value;
    race_new_hi = race_may_known ? MAX(race_new_hi, value) : value;
    race_may_known = true;
    if ((race_cycle_count == 0U) || !slot->same(sent, &race_cycles[race_cycle_head].sent)) {
      race_same_n = 0U;
      race_same_age = 0U;
    }
    race_same_age = MIN(race_same_age + 1U, 0xFFFFU);
    race_hold_age = MIN(race_hold_age + 1U, 0xFFFFU);
    race_hold_load -= MIN(race_hold_load, 1U);
    race_miss_age = MIN(race_miss_age + 1U, RACE_MISS_KEEP);
    race_echo_age = MIN(race_echo_age + 1U, 0xFFFFU);
  }
}

// It left the bus, clear of the read or not. behind: the sender's frame came after the read, which found our frame before this one.
static void race_sure_done(const RaceSlot *slot, bool lost, bool behind) {
  race_urgent = (slot->hold_on_change != 0) && lost && race_need;
  race_need = false;
  if ((slot->hold_on_change != 0) && !lost && (race_cycle_count > (behind ? 1U : 0U))) {
    int32_t value = slot->value(&race_cycles[race_cycle_head].sent);
    int32_t has = behind ? slot->value(&race_cycles[(race_cycle_head + RACE_READ_RING - 1U) % RACE_READ_RING].sent) : value;
    race_may_lo = MIN(race_new_lo, has);
    race_may_hi = MAX(race_new_hi, has);
    race_new_lo = MIN(value, has);
    race_new_hi = MAX(value, has);
    race_sure_n = MIN(race_sure_n + 1U, RACE_SURE_READS);
    if (!behind || (race_same_age > 1U)) {
      race_same_n = MIN(race_same_n + 1U, RACE_SURE_READS);
    }
  }
}

// A frame of ours was queued for this cycle.
static void race_read_sent(const RaceSlot *slot, const CANPacket_t *sent) {
  race_sure_sent(slot, sent);
  race_cycle_head = (race_cycle_head + 1U) % RACE_READ_RING;
  race_cycles[race_cycle_head].sent = *sent;
  race_cycles[race_cycle_head].inside = 0U;
  race_cycles[race_cycle_head].behind = false;
  race_cycles[race_cycle_head].across = false;
  if (race_cycle_count < RACE_READ_RING) {
    race_cycle_count += 1U;
  }
}

// It left the bus: which reads fell between the sender's frame and it.
static void race_read_done(const RaceSlot *slot, uint32_t sender_end, uint32_t ours_end) {
  uint8_t inside = 0U;
  bool behind = false;
  bool across = false;
  if ((slot->echo_addr != 0U) && race_track_locked(&race_beacon)) {
    uint32_t beacon = race_track_next(&race_beacon);
    if (race_read_timed()) {
      uint32_t read = race_nearest_read(slot, beacon + race_read_phase, sender_end);
      int32_t half = (int32_t)race_read_half_us(slot);
      int32_t off = race_diff(sender_end, read);
      int32_t near = half + (int32_t)RACE_LOST_NEAR_US;
      race_sure_done(slot, (off <= near) && (race_diff(ours_end, read) > -near), off > 0);
      behind = (off > half) && (off <= ((int32_t)RACE_READ_OVER_LATE_US + half + (int32_t)race_sender_dur));
      across = (off <= half) && (race_diff(ours_end, read) > -half);
    }
    for (uint8_t k = 0U; (k < RACE_READS) && (slot->read_us[k] != 0U); k++) {
      uint32_t read = race_nearest(slot, beacon - slot->read_us[k], sender_end);
      int32_t late = (slot->read_alt_us != 0U) ? (int32_t)RACE_READ_ALT_HALF_US : 0;  // the read may be that much later than listed
      if ((race_diff(read, sender_end) >= -late) && (race_diff(ours_end, read) > 0)) {
        inside |= (uint8_t)(1U << k);
      }
    }
  }
  race_cycles[race_cycle_head].inside = inside;
  race_cycles[race_cycle_head].behind = behind;
  race_cycles[race_cycle_head].across = across;
}

// Whether a stale echo is a read that came late: holds end later from here on.
static bool race_read_was_late(void) {
  bool behind = false;
  bool across = false;
  for (uint32_t age = RACE_READ_LAG_MIN; age <= RACE_READ_LAG_MAX; age++) {
    const RaceCycle *cycle = &race_cycles[(race_cycle_head + RACE_READ_RING - age) % RACE_READ_RING];
    behind = behind || cycle->behind;
    across = across || cycle->across;
  }
  return behind && !across;
}

// The receiver's echo frame.
static void race_read_echo(const RaceSlot *slot, const CANPacket_t *echo) {
  race_echo_age = 0U;
  if ((slot->hold_on_change != 0) && (race_cycle_count >= RACE_MISS_AGES) && !slot->probe && !race_cal_active && !race_read_ours(echo, RACE_MISS_AGES)) {
    race_miss_age = 0U;
  }
  // not in the parked test, which holds nothing, or the measurement, which moves our frame about on purpose
  if ((race_cycle_count >= RACE_READ_RING) && !slot->probe && !race_cal_active) {
    race_telemetry.echo_frames += 1U;
    if (race_read_ours(echo, RACE_READ_RECENT)) {
      race_read_stale = 0U;
      (void)memset(race_read_votes, 0, sizeof(race_read_votes));
    } else {
      uint8_t found = 0U;
      uint32_t explain = 0U;
      race_read_stale += 1U;
      race_telemetry.echo_stale += 1U;
      race_sure_reset();  // it has none of our last frames
      race_read_late = race_read_late || race_read_was_late();
      for (uint8_t k = 0U; (k < RACE_READS) && (slot->read_us[k] != 0U); k++) {
        uint32_t n = 0U;
        for (uint32_t age = RACE_READ_LAG_MIN; age <= RACE_READ_LAG_MAX; age++) {
          if ((race_cycles[(race_cycle_head + RACE_READ_RING - age) % RACE_READ_RING].inside & (1U << k)) != 0U) {
            n += 1U;
          }
        }
        if (n >= RACE_READ_LAG_NEED) {
          race_read_votes[k] += 1U;
        }
        if ((race_read_votes[k] + 1U) >= race_read_stale) {
          explain += 1U;
          found = k;
        }
      }
      bool every = (race_read_kind == RACE_READ_EVERY);
      if ((race_read_stale >= RACE_READ_STALE) && (((explain == 1U) && !race_read_is(slot, found)) || every)) {
        // a receiver that checks every frame loses no race: one lost under Every has a read after all, the one
        // that explains it or, with none that does, the burst's until the next stop measures
        if (explain != 1U) {
          found = 0U;
        }
        if (every) {
          race_read_every_off = true;
        }
        race_read_set((found == 0U) ? RACE_READ_BURST : RACE_READ_TIMED, slot->period_us - slot->read_us[found], 0U, RACE_CAL_SRC_ECHO);
        race_telemetry.read_moves += 1U;
        race_read_restart();  // the echo trails the move: judge it again once the ring has turned over
      }
    }
  }
}

#endif  // BOARD_DRIVERS_RACE_READ_H
