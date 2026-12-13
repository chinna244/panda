#ifndef BOARD_DRIVERS_RACE_BUS_HOLD_H
#define BOARD_DRIVERS_RACE_BUS_HOLD_H

// Part of the race slot driver (board/drivers/race.h).

#include "board/drivers/race_declarations.h"
#include "board/drivers/race_timing.h"
#include "board/drivers/race_probe.h"

// The arbitration hold (slot period_us != 0, the Mitsubishi PCM only): hold frames keep the bus
// from just before the sender's frame until the receiver's beacon. See the overview in race.h.

// ---- the hold

static bool race_hold_armed = false;    // a hold is set up for the sender's next frame
static bool race_hold_sent = false;     // it ran: a hold frame stays pending until the beacon's frame
static uint32_t race_hold_until = 0U;   // or until then
static uint32_t race_hold_beacon = 0U;  // the beacon start it waits for
static uint32_t race_hold_t0 = 0U;      // when its first frame was queued
static uint32_t race_sender_dur = 0U;   // the sender's last frame, us on the bus

#define RACE_HOLD_MAX_US 4000  // the longest the bus is held
// Hold frames stop being queued this long after the beacon's earliest start, seen or not: it starts
// late by its sender's interrupt latency and by a hold frame already on the bus.
#define RACE_HOLD_OVER_US 700U
// A sender frame that starts within this of a hold's start was kept back by it and by the burst:
// it says nothing about the sender's schedule.
#define RACE_HELD_US 5000
// A hold never queues more frames than fit in RACE_HOLD_MAX_US (the shortest hold frame is over
// 200 us), whatever the timer says.
#define RACE_HOLD_QUEUE_MAX 24U
static uint32_t race_hold_queued = 0U;
// A bus error switches the holds off for this many sender frames (5 s at 50 Hz): the race goes on
// without them, and a bus in trouble is not loaded further.
#define RACE_ERROR_PAUSE 250U
static bool race_errors_known = false;
static uint32_t race_hold_pause = 0U;

static void race_hold_errors(const RaceSlot *slot) {
  static uint32_t race_errors_seen = 0U;
  uint32_t errors = race_hw_errors(slot->bus);
  if (race_errors_known && (errors != race_errors_seen)) {
    race_telemetry.bus_errors += errors - race_errors_seen;
    race_hold_pause = RACE_ERROR_PAUSE;
  } else if (race_hold_pause > 0U) {
    race_hold_pause -= 1U;
  } else {
    // no error, no pause
  }
  race_errors_seen = errors;
  race_errors_known = true;
  race_telemetry.hold_paused = (race_hold_pause > 0U) ? 1U : 0U;
}

// The time of a periodic event at t, nearest ref.
static uint32_t race_nearest(const RaceSlot *slot, uint32_t t, uint32_t ref) {
  int32_t x = race_diff(t, ref);
  int32_t per = (int32_t)slot->period_us;
  while (x > (per / 2)) {
    x -= per;
  }
  while (x <= -(per / 2)) {
    x += per;
  }
  return ref + (uint32_t)x;
}

static void race_hold_frame(const RaceSlot *slot, CANPacket_t *h) {
  (void)memset(h, 0, sizeof(CANPacket_t));
  h->extended = 1U;
  h->addr = slot->hold_addr;
  h->bus = slot->bus;
  h->data_len_code = 8U;  // eight zero bytes: the longest frame stuffing allows
  can_set_checksum(h);
}

// Decides, at the sender's frame, whether its next frame needs a hold, and arms it. It does when
// its frame and ours would not both be done before the beacon starts (hold_gap_us after its
// frame), and still when it is due up to hold_after_us past the beacon's earliest start, since the
// beacon may start that late. The hold runs from its earliest start minus the lead.
static void race_hold_plan(const RaceSlot *slot, uint32_t now) {
  bool due = false;
  uint32_t slack = race_track_slack(&race_sender);
  uint32_t next = race_track_next(&race_sender) - slack;  // the earliest it can be
  uint32_t start = next - slot->hold_lead_us;
  uint32_t beacon = 0U;
  race_hold_armed = false;
  race_hold_errors(slot);
  if (race_track_locked(&race_sender) && race_track_locked(&race_beacon)) {
    beacon = race_nearest(slot, race_track_next(&race_beacon), next);
    int32_t x = race_diff(beacon, next);  // the beacon's start after the sender's earliest start
    int32_t before = (int32_t)race_sender_dur + (int32_t)slot->hold_gap_us + (int32_t)slack;
    due = (x > -(int32_t)slot->hold_after_us) && (x <= before) &&
          (race_diff(beacon + RACE_HOLD_OVER_US, start) <= RACE_HOLD_MAX_US);
  }
  if ((race_probe.active && (race_probe.hold_mode == 1U)) || (race_hold_pause > 0U)) {
    due = false;
  }
  if (due && (race_diff(start, now) > 1000)) {
    race_hold_beacon = beacon;
    race_hold_until = beacon + RACE_HOLD_OVER_US;
    race_hw_timer_arm(RACE_TIMER_HOLD, start);
    race_hold_armed = true;
  }
  race_telemetry.sender_next = next;
  race_telemetry.hold_due = race_hold_armed ? 1U : 0U;
}

// The hold timer: a hold frame in each hold buffer, so one is always pending while the other is
// on the bus. race_tx_done queues each again until race_hold_until.
void race_timer_hold(void) {
  const RaceSlot *slot = race_cur_slot;
  if (race_hold_armed && (slot != NULL) && (slot->period_us != 0U)) {
    CANPacket_t h;
    race_hold_frame(slot, &h);
    race_hold_sent = true;
    race_hold_t0 = microsecond_timer_get();
    race_hold_queued = 0U;
    for (uint8_t i = 0U; i < RACE_HOLD_FRAMES; i++) {
      if (race_hw_send(slot->bus, RACE_BUF_HOLD + i, &h, false)) {
        race_hold_queued += 1U;
      }
    }
    race_telemetry.holds += 1U;
    race_telemetry.hold_frames += race_hold_queued;
    race_telemetry.hold_t0 = race_hold_t0;
  }
  race_hold_armed = false;
}

static void race_hold_requeue(uint8_t buf, uint32_t now) {
  const RaceSlot *slot = race_cur_slot;
  if (race_hold_sent && (slot != NULL) && (race_diff(race_hold_until, now) > 0) && (race_hold_queued < RACE_HOLD_QUEUE_MAX)) {
    if (race_hw_resend(slot->bus, buf)) {
      race_hold_queued += 1U;
      race_telemetry.hold_frames += 1U;
    }
  }
}

// No more hold frames: none queued again, and the pending ones dropped.
static void race_hold_end(const RaceSlot *slot, uint32_t now) {
  race_hold_until = now;
  for (uint8_t i = 0U; i < RACE_HOLD_FRAMES; i++) {
    if (race_hw_pending(slot->bus, RACE_BUF_HOLD + i)) {
      race_hw_cancel(slot->bus, RACE_BUF_HOLD + i);
    }
  }
}

// At the sender's frame (start: its start on the bus): the hold, if one ran, is over. Returns
// whether it kept this frame back.
static bool race_hold_stop(const RaceSlot *slot, uint32_t now, uint32_t start, uint32_t dur) {
  bool delayed = false;
  if (race_hold_sent) {
    race_hold_end(slot, now);  // before ours is queued: a hold frame beats it
    if (race_diff(start + dur, race_hold_beacon) <= 0) {
      race_telemetry.hold_misses += 1U;  // the sender's frame got in ahead of the beacon
    } else {
      race_telemetry.hold_hits += 1U;
    }
    delayed = (race_diff(start, race_hold_t0) > 0) && (race_diff(start, race_hold_t0) <= RACE_HELD_US);
  }
  race_hold_sent = false;
  return delayed;
}

#endif  // BOARD_DRIVERS_RACE_BUS_HOLD_H
