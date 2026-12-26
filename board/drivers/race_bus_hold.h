#ifndef BOARD_DRIVERS_RACE_BUS_HOLD_H
#define BOARD_DRIVERS_RACE_BUS_HOLD_H

// Part of the race slot driver (board/drivers/race.h).

#include "board/drivers/race_declarations.h"
#include "board/drivers/race_timing.h"

// The arbitration hold (slot period_us != 0): hold frames keep the bus
// from just before the sender's frame until the receiver's beacon. See the overview in race.h.

// ---- the hold

static bool race_hold_armed = false;    // a hold is set up for the sender's next frame
static bool race_hold_sent = false;     // it ran: a hold frame stays pending until the beacon's frame
static uint32_t race_hold_until = 0U;   // or until then
static uint32_t race_hold_beacon = 0U;  // the beacon start it waits for
static uint32_t race_hold_t0 = 0U;      // when its first frame was queued
static uint32_t race_sender_dur = 0U;   // the sender's last frame, us on the bus
static bool race_hold_cut = false;      // the hold planned starts later than it would, to stay within the longest hold
// Where the receiver reads (race_cal.h measures it, race_read.h finds it from a lost race, openpilot
// hands back what was measured on an earlier drive). In the beacon's burst, or not known: the hold
// ends when the beacon is seen. Timed: race_read_phase after the beacon's start, on a free bus, and
// the hold runs by the clock to just past it. None: no read was found where ours can be put; with
// the place the measurement could not look at it is held for there (below), without one as for the burst.
#define RACE_READ_BURST 0U
#define RACE_READ_TIMED 1U
#define RACE_READ_NONE 2U
// Every: the receiver has no read of its own to hold for. It checks each frame as it finds it and drops the
// sender's as a repeat of ours (a Denso PCM, every 5 ms), so ours right behind the sender's frame wins wherever
// that falls, and no hold is armed. race_cal.h says how that is told from a read; race_read.h takes it back.
#define RACE_READ_EVERY 3U
static uint8_t race_read_kind = RACE_READ_BURST;
static uint32_t race_read_phase = 0U;
static uint32_t race_read_half = 0U;  // and how far either side of that it may be: the hold is that much longer

// None comes with the one place the measurement could not look, the sender's own frame as it was then: a read
// there is the only read such a receiver can have, and the sender's frame lands either side of it as the bus has
// it jitter (sim, 2026-12-17: with no hold one radar frame in ten was taken). So that place is held for like a
// timed read's, which costs holds only while the sender's frame is near it.
static bool race_read_timed(void) {
  return (race_read_kind == RACE_READ_TIMED) || ((race_read_kind == RACE_READ_NONE) && (race_read_half != 0U));
}

#define RACE_READ_OVER_US 300U  // a hold timed to a read ends this long after it: the beacon's tick is seen through its latency
// A receiver whose read slips behind other work takes the sender's frame a hold let go just after the read: up to
// 1.1 ms after it (SHBT-188K2-F, tester e35248afdcdb8f0f, drive 000000b9: the radar's frame starting 0.5 to 1.1 ms
// after a read measured right was taken 16 times in a minute and cruise ended). Once the echo shows that (race_read.h),
// holds end this long after the read for the rest of the mode. No other receiver has shown one, and none pays for it.
#define RACE_READ_OVER_LATE_US 1200U
static bool race_read_late = false;

// How long after the read a hold timed to it ends.
static uint32_t race_read_over(void) {
  return race_read_late ? RACE_READ_OVER_LATE_US : RACE_READ_OVER_US;
}

// The read in use, and who placed it (RACE_CAL_SRC_*): what the hold runs on is what the telemetry says.
static void race_read_set(uint8_t kind, uint32_t phase_us, uint32_t half_us, uint8_t source) {
  bool timed = (kind == RACE_READ_TIMED) || (kind == RACE_READ_NONE);
  race_read_kind = kind;
  race_read_phase = timed ? phase_us : 0U;
  race_read_half = timed ? half_us : 0U;
  race_telemetry.read = kind;
  race_telemetry.read_phase = race_read_phase;
  race_telemetry.cal_source = source;
}
static bool race_hold_to_beacon = true;  // the running hold ends at the beacon's frame

// ---- fork: holds only for a command the receiver may not have (slot hold_on_change)
// A receiver that ignores a repeat keeps the last frame of ours it took through a read of the sender's (PW67-188K2-E: 298,987
// echoes with the two commands apart, none the sender's). A lost read then costs nothing while openpilot asks for the same,
// and the sender's frame is left alone: held every cycle near the read, 50 a second, the Mazda radar ended cruise with a
// fault five times (routes 00000043, 0000004f, 00000076). So a hold runs only when what the receiver may still have is further
// than hold_on_change from openpilot's newest request, or differs in anything but the value and the counter, and until it is
// known to have it: two reads of ours, as one was not always enough (route 00000076 t+138.7).
// Such a receiver may read at one of two places, read_alt_us apart, by how it powered up (6.0 to 6.2 and 16.3 to 16.6 ms after
// 0xFD): both are taken to be read, whichever was measured or stored.
#define RACE_READ_ALT_HALF_US 500U  // how far off either place the read may be
#define RACE_LOST_NEAR_US 200U      // past that, a read this close to either frame may have been lost
#define RACE_SURE_READS 2U
// Fewer holds were not enough: they came 20 to 33 a second while the command moved (a launch, braking), and the radar ended cruise
// twice within a second of that (routes 00000077 t+733, 00000079 t+256.5). None of 7 such ends came with fewer than 20 in the
// second before. And most were for nothing: a drive with none at all, through every place of the radar's frame, never had the
// echo behind (00000075, 1,020 s). So:
// - a hold needs proof: the echo showed the receiver behind our frames within the last RACE_MISS_KEEP (the two schedules drift by
//   63 us a second, so a read that misses goes on missing for seconds), or our frame changed in more than the value, which the
//   echo does not show, or the request is well below all it may have: braking does not wait for the echo, 3 frames behind.
//   With no echo coming there is nothing to wait for: held for as if it were behind
#define RACE_MISS_KEEP 500U      // frames
#define RACE_ECHO_LOST 5U        // frames of ours with none
// - holds are few: one in RACE_HOLD_EVERY frames, about 10 in a second and half of what the radar ended cruise after, and one more for a
//   change of the radar's stop bits. With what it has unknown they come in pairs, as it may need both reads. Only where it may have
//   RACE_HOLD_SHORT too little brake (0.4 m/s2) do they come RACE_HOLD_SOON apart: at the usual rate a hard brake fell 1.5 m/s2 behind. A
//   receiver that follows none of them is not brought back by more: openpilot ends the race on its echo (opendbc carstate
//   update_race, RACE_FREEZE_T)
#define RACE_HOLD_SHORT 410      // in the slot's value
#define RACE_HOLD_SOON 3U
#define RACE_HOLD_EVERY 6U
#define RACE_HOLD_NEAR_LESS 205  // the request this far below it, in the slot's value (0.2 m/s2: braking), is not near,
#define RACE_HOLD_NEAR_MORE 307  // nor this far above
static int32_t race_want = 0;         // openpilot's newest request, as the slot values it,
static int32_t race_want_sent = 0;    // the one our last frame was built from,
static int32_t race_last = 0;         // and what that frame came to: the mode may send the sender's own value instead
static uint32_t race_sure_n = 0U;     // its reads of ours, up to RACE_SURE_READS,
static uint32_t race_same_n = 0U;     // the same since a frame last differed in more than the value,
static uint32_t race_same_age = 0U;   // and our frames since
static bool race_may_known = false;   // a frame of ours has gone since the last reset: the bounds below hold
static int32_t race_may_lo = 0;       // all the receiver may have: our frames from its last read of ours but one
static int32_t race_may_hi = 0;
static int32_t race_new_lo = 0;       // what it has if its last read of ours was enough
static int32_t race_new_hi = 0;
static uint32_t race_hold_age = 0xFFFFU;  // our frames since the last hold: kept through everything, so no reset gets around the spacing
static uint32_t race_hold_load = 0U;      // RACE_HOLD_EVERY a hold, one off a frame
static uint32_t race_hold_run = 0U;       // holds in a row, the last one included
static uint32_t race_echo_age = 0U;       // our frames since the last echo
static uint32_t race_miss_age = RACE_MISS_KEEP;  // our frames since the echo last showed the receiver behind
static bool race_need = false;        // the last hold due was needed (race_hold_needed),
static bool race_urgent = false;      // and its read was lost all the same: the next one waits for no kept frame

static void race_sure_reset(void) {
  race_may_known = false;
  race_sure_n = 0U;
  race_same_n = 0U;
  race_same_age = 0U;
  race_need = false;
  race_urgent = false;
}

static uint32_t race_read_half_us(const RaceSlot *slot) {
  return (slot->read_alt_us != 0U) ? MAX(race_read_half, RACE_READ_ALT_HALF_US) : race_read_half;
}

// The measurement (race_cal.h) has the race: no hold, since it times our frame against the sender's,
// but the one it asks for to check its answer, which keeps the sender's next frame back this long.
static bool race_cal_active = false;
static uint32_t race_cal_hold_us = 0U;

// Whether the sender's frame has to be kept off the coming read.
static bool race_hold_needed(const RaceSlot *slot) {
  bool needed = true;
  if ((slot->hold_on_change != 0) && !race_cal_active) {
    bool timed = race_read_timed();  // or its reads are not known apart, and only the echo tells of them
    int32_t next = race_last + (race_want - race_want_sent);  // what the coming frame of ours will be
    bool sure = timed && (race_sure_n >= RACE_SURE_READS) && (race_same_n >= RACE_SURE_READS);
    bool has = sure && ((next - race_may_lo) <= slot->hold_on_change) && ((race_may_hi - next) <= slot->hold_on_change);
    bool near = ((race_may_hi - next) <= RACE_HOLD_NEAR_LESS) && ((next - race_may_lo) <= RACE_HOLD_NEAR_MORE);
    bool proven = (race_miss_age < RACE_MISS_KEEP) || (race_echo_age > RACE_ECHO_LOST) || (sure && ((race_may_hi - next) > RACE_HOLD_NEAR_LESS)) || (timed && (race_same_n < RACE_SURE_READS));
    bool few = race_hold_load <= ((race_same_n < RACE_SURE_READS) ? RACE_HOLD_EVERY : 0U);
    bool brake = race_may_known && ((race_may_hi - next) > RACE_HOLD_SHORT);
    bool slow = sure ? near : (race_hold_run >= RACE_SURE_READS);  // after a pair the next waits longer
    bool apart = race_hold_age >= (slow ? RACE_HOLD_EVERY : RACE_HOLD_SOON);
    bool second = !sure && (race_hold_age == 1U) && (race_hold_run == 1U);  // of a pair
    needed = !has && proven && (((few || brake) && apart) || second);
  }
  return needed;
}

// The longest the bus is held, and how much longer for the lead the bus has taught (race_track_spread):
// a hold that leads by more must not reach less far for it. Owner's car, drive 000001fb: with a
// lead of 0.9 ms half the holds were cut to 4 ms, and where the sender's frame was due over 3.3 ms
// ahead of the beacon the hold started behind it (477 of 6,913).
#define RACE_HOLD_MAX_US 4000
#define RACE_HOLD_MAX_MORE_US 1000U
// Hold frames stop being queued this long after the beacon's earliest start, seen or not: it starts
// late by its sender's interrupt latency and by a hold frame already on the bus.
#define RACE_HOLD_OVER_US 700U
// A hold never queues more frames than fit in RACE_HOLD_MAX_US (the shortest hold frame is over
// 200 us), whatever the timer says.
#define RACE_HOLD_QUEUE_MAX 24U
static uint32_t race_hold_queued = 0U;
// A burst of bus errors switches the holds off for this many sender frames (5 s at 50 Hz): the race goes on
// without them, and a bus in trouble is not loaded further.
#define RACE_ERROR_PAUSE 250U
// A burst is RACE_ERROR_BURST of them within RACE_ERROR_WINDOW frames (1 s). Fewer are a car's bus as it is, and the
// holds do not raise them (18 drives, 2026-12-18: 0.04 a minute holding, 0.10 not racing). Two within 30 s used to
// pause: tester e35248afdcdb8f0f's bus has one every 90 s with nothing wrong, and on drive 000000bd two 24 s apart
// ended cruise, since even 0.5 s without the hold, with the sender's frame where the receiver reads, loses the race
// (opendbc RACE_RADAR_TAKEN). A controller on its way to error passive has at least 16 in a few ms.
// The pause and the window count the sender's frames whether the race runs or not (race_rx_sender). Counted only in raced
// frames, a pause from errors at a stop waited out the minutes until cruise engaged (same tester, drive 0000009f:
// holds off as the race began, the radar took the PCM).
#define RACE_ERROR_BURST 3U
#define RACE_ERROR_WINDOW 50U
static bool race_errors_known = false;
static uint32_t race_hold_pause = 0U;
static uint32_t race_error_age = RACE_ERROR_WINDOW;  // sender frames since the window opened, with its first error,
static uint32_t race_error_n = 0U;                   // and the errors in it
// A sender's frame that starts within this of a hold's start was on the bus first; later, it found
// the bus open between two hold frames. One hold frame's length, about.
#define RACE_HOLD_LATE_US 350

static uint16_t race_count16(uint16_t count) {
  return (count < 0xFFFFU) ? (uint16_t)(count + 1U) : count;
}

static void race_hold_errors(const RaceSlot *slot) {
  static uint32_t race_errors_seen = 0U;
  uint32_t errors = race_hw_errors(slot->bus);
  uint32_t more = race_errors_known ? (errors - race_errors_seen) : 0U;
  if (race_hold_pause > 0U) {
    race_hold_pause -= 1U;
  }
  if (more != 0U) {
    race_telemetry.bus_errors += more;
    if (race_error_age >= RACE_ERROR_WINDOW) {
      race_error_age = 0U;
      race_error_n = 0U;
    }
    race_error_n += more;
    if (race_error_n >= RACE_ERROR_BURST) {
      race_hold_pause = RACE_ERROR_PAUSE;
    }
  }
  if (race_error_age < RACE_ERROR_WINDOW) {
    race_error_age += 1U;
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

// The read at t, or a period or read_alt_us from it, nearest ref.
static uint32_t race_nearest_read(const RaceSlot *slot, uint32_t t, uint32_t ref) {
  uint32_t read = race_nearest(slot, t, ref);
  if (slot->read_alt_us != 0U) {
    uint32_t other = race_nearest(slot, t + slot->read_alt_us, ref);
    int32_t a = race_diff(read, ref);
    int32_t b = race_diff(other, ref);
    if (((b < 0) ? -b : b) < ((a < 0) ? -a : a)) {
      read = other;
    }
  }
  return read;
}

static void race_hold_frame(const RaceSlot *slot, CANPacket_t *h) {
  (void)memset(h, 0, sizeof(CANPacket_t));
  h->extended = 1U;
  h->addr = slot->hold_addr;
  h->bus = slot->bus;
  h->data_len_code = 8U;  // eight zero bytes: the longest frame stuffing allows
  can_set_checksum(h);
}

// ---- frames kept in their place
// A hold keeps every frame above hold_addr off the bus, not only the sender's: one due while it runs goes out late, after
// the hold. The Mazda radar reads the PCM's CRZ_EVENTS and the DSC's 0x21E, both due a few ms after 0xFD, on its own
// schedule. Under a hold timed to a read 6.2 ms after 0xFD that ran across them it ended cruise (FCW_ALARM 6) twice in
// 55 s, each time as the hold began to catch one of them (PW67-188K2-E, route ff7df7d6f9c3403b/00000043): once
// CRZ_EVENTS on some cycles, once 0x21E. Holds that never reach them (the burst's, one timed 4 ms before 0xFD) it never
// minded, and neither the order alone nor a steady delay explains both drops. So a hold leaves them alone.
// The slot's keep_addrs are placed against the beacon, and a hold that would start ahead of one waits for it to go out,
// then starts at once. It waits until the latest start that still covers the read if the sender's frame gets in
// first: ours follows the sender's frame at once and is done RACE_KEEP_ROOM_US and two frames before the read. Holds
// to the beacon never wait: the beacon comes first. The sender's frame going first is no miss: ours goes after it.
// Nothing changes for a hold that ends before such a frame is due or starts after it.
#define RACE_KEEP_JITTER_US 50    // a kept frame's lateness is taken this much larger than seen
#define RACE_KEEP_ROOM_US 500U    // what may get the bus between the sender's frame, ours and the read (a train)
#define RACE_KEEP_ARM_US 50       // a fallback closer than this to now starts the hold at once
#define RACE_KEEP_EARLY_US 2000   // a kept frame this far ahead of its place is the last cycle's
#define RACE_KEEP_BACKLOG_US 3000  // a kept frame starting this soon after a hold ended may have queued behind it
// Where each kept frame starts, us after the beacon's start: the earliest of its unheld frames, drifting up slowly to
// later ones (a frame only ever starts late). The PCM sends CRZ_EVENTS on the beacon's own clock; the DSC's 0x21E drifts
// against it by under 2 us a cycle, which the place follows.
#define RACE_KEEP_LEARNED 8U      // unheld frames before a kept frame's place is trusted
#define RACE_KEEP_FOLLOW 16U      // a later start moves the place 1/16 of the way
static uint32_t race_keep_off[RACE_KEEPS];
static uint32_t race_keep_late[RACE_KEEPS];  // the latest an unheld one has started after its place, us (wears off)
static uint32_t race_keep_due[RACE_KEEPS];   // where the armed hold expects each
static uint16_t race_keep_n[RACE_KEEPS];
static uint32_t race_hold_ended = 0U;     // when the last hold's frames stopped
static uint8_t race_keep_risk = 0U;       // bit k: keep_addrs[k] is due inside the armed hold
static uint8_t race_keep_wait = 0U;       // of those, the ones the hold waits for that are not yet on the bus
static uint8_t race_keep_got = 0U;        // kept frames that went out since the hold was planned
static bool race_hold_deferred = false;   // the hold's timer ran with a kept frame still to come
static bool race_hold_waited = false;     // the running hold started after waiting for one
static uint32_t race_hold_latest = 0U;    // and the hold starts by then whatever comes

static void race_keep_reset(void) {
  (void)memset(race_keep_off, 0, sizeof(race_keep_off));
  (void)memset(race_keep_n, 0, sizeof(race_keep_n));
  (void)memset(race_keep_late, 0, sizeof(race_keep_late));
  (void)memset(race_keep_due, 0, sizeof(race_keep_due));
  race_hold_ended = 0U;
  race_keep_risk = 0U;
  race_keep_wait = 0U;
  race_keep_got = 0U;
  race_hold_deferred = false;
  race_hold_waited = false;
  race_hold_latest = 0U;
}

static uint32_t race_popcount8(uint8_t x) {
  uint32_t n = 0U;
  for (uint8_t b = x; b != 0U; b &= (uint8_t)(b - 1U)) {
    n += 1U;
  }
  return n;
}

// The kept frames a hold from start to until reaches (race_keep_risk), and of those the ones it waits for: due before
// latest, the latest it can start.
static uint8_t race_keep_plan(const RaceSlot *slot, uint32_t start, uint32_t until, uint32_t latest) {
  uint8_t wait = 0U;
  race_keep_risk = 0U;
  for (uint8_t k = 0U; (k < RACE_KEEPS) && race_track_locked(&race_beacon); k++) {
    if ((slot->keep_addrs[k] != 0U) && (race_keep_n[k] >= RACE_KEEP_LEARNED)) {
      uint32_t due = race_nearest(slot, race_track_next(&race_beacon) + race_keep_off[k], start);
      uint32_t late = race_keep_late[k] + (uint32_t)RACE_KEEP_JITTER_US;
      race_keep_due[k] = due;
      if ((race_diff(due + late, start) > 0) && (race_diff(until, due) > 0)) {
        race_keep_risk |= (uint8_t)(1U << k);
        if (race_diff(latest, due) > 0) {
          wait |= (uint8_t)(1U << k);
        }
      }
    }
  }
  return wait;
}

// Decides, at the sender's frame, whether its next frame needs a hold, and arms it. It does when
// its frame and ours would not both be done before the beacon starts (hold_gap_us after its
// frame), and still when it is due up to hold_after_us past the beacon's earliest start, since the
// beacon may start that late. The hold runs from its earliest start minus the lead (the slot's, and
// how far off the prediction has been seen to be), or from as early as the longest hold allows. With
// the receiver's read on a free bus (RACE_READ_TIMED), the read takes the beacon's place.
static void race_hold_plan(const RaceSlot *slot, uint32_t now) {
  bool due = false;
  uint32_t slack = race_track_slack(&race_sender);
  uint32_t next = race_track_earliest(&race_sender);
  uint32_t start = next - slot->hold_lead_us - race_track_spread(&race_sender);
  uint32_t beacon = 0U;
  race_hold_armed = false;
  race_hold_cut = false;
  bool to_beacon = !race_read_timed();
  uint32_t half = to_beacon ? 0U : race_read_half_us(slot);
  uint32_t over = to_beacon ? RACE_HOLD_OVER_US : (race_read_over() + half);
  bool locked = race_track_locked(&race_sender) && race_track_locked(&race_beacon);
  if (locked) {
    // what the sender's frame must not get in ahead of: the beacon, or the read itself
    uint32_t target = race_track_next(&race_beacon) + (to_beacon ? 0U : race_read_phase);
    beacon = to_beacon ? race_nearest(slot, target, next) : race_nearest_read(slot, target, next);
    int32_t x = race_diff(beacon, next);  // its start after the sender's earliest start
    // the sender's frame may start as late after its earliest start as the bus has been seen to keep it
    int32_t before = (int32_t)race_sender_dur + (int32_t)slot->hold_gap_us + (int32_t)slack + (int32_t)half +
                     (int32_t)race_sender.late;
    int32_t after = (int32_t)slot->hold_after_us + (int32_t)half;
    if (!to_beacon) {
      after += (int32_t)race_read_over() - (int32_t)RACE_READ_OVER_US;  // a read that comes late is held for as late
    }
    due = (x > -after) && (x <= before);
    int32_t longest = RACE_HOLD_MAX_US + (int32_t)MIN(race_track_spread(&race_sender), RACE_HOLD_MAX_MORE_US);
    if (due && (race_diff(beacon + over, start) > longest)) {
      // too long: a hold that starts late covers the read all the same, one that is left out covers nothing
      start = (beacon + over) - (uint32_t)longest;
      race_hold_cut = true;  // counted when it runs (race_hold_begin): one planned is not one started
    }
  }
  if (race_read_kind == RACE_READ_EVERY) {
    due = false;
  }
  if (race_cal_active) {
    due = locked && (race_cal_hold_us != 0U);
    to_beacon = false;
    over = 0U;
    beacon = next + race_cal_hold_us;
    race_hold_cut = false;  // the measurement's own hold
  }
  if (slot->probe || (race_hold_pause > 0U)) {
    due = false;
  }
  race_keep_risk = 0U;
  race_keep_wait = 0U;
  race_keep_got = 0U;
  race_hold_deferred = false;
  if (due && !race_cal_active && !to_beacon) {
    // the latest start from which ours, following the sender's frame at once, is still done before the read
    // (fork: with two places, for a read near this one: ours a little late for one further off costs an update, and the hold
    // waits for the kept frame as it does for a measured read)
    uint32_t reach = (slot->read_alt_us != 0U) ? MIN(half, RACE_LOST_NEAR_US) : half;
    race_hold_latest = beacon - reach - (2U * race_sender_dur) - RACE_KEEP_ROOM_US;
    race_keep_wait = race_keep_plan(slot, start, beacon + over, race_hold_latest);
  }
  if (due && (race_diff(start, now) > 1000)) {
    race_hold_beacon = beacon;
    race_hold_until = beacon + over;
    race_hold_to_beacon = to_beacon;
    race_hw_timer_arm(RACE_TIMER_HOLD, start);
    race_hold_armed = true;
    if (!race_cal_active) {
      uint32_t span = (uint32_t)CLAMP(race_diff(race_hold_until, start), 0, 0xFFFF);
      race_telemetry.hold_lead = (uint16_t)CLAMP(race_diff(next, start), 0, 0xFFFF);
      race_telemetry.hold_span_max = (uint16_t)MAX(span, (uint32_t)race_telemetry.hold_span_max);
    }
  }
  race_telemetry.read_over = (uint16_t)race_read_over();
  race_telemetry.sender_next = next;
  race_telemetry.hold_due = race_hold_armed ? 1U : 0U;
}

// ---- the feedback guard
// The Mazda angle EPS's feedback (0x6B2, opendbc safety mazda_angle.h MAZDA_ANGLE_FB) is the lowest-priority frame on
// the slot's bus. The EPS sends it every 12 ms from one mailbox and drops a new one while the last is still there, and
// the panda refuses a steering frame once the last 0x6B2 it has is 48 ms old. A hold keeps it off the bus with every
// frame above the sender's, and what queued behind the hold goes first after it, so a 0x6B2 caught by a hold waits
// out the hold and that backlog. Owner's car, drives 000001fe and 00000200: every 10 s with holds running lost 0x6B2s
// (a quarter of them under 4.5 ms holds every cycle, the counter continuous: each one dropped because the one before
// was still waiting), none without, and the feedback went 40-50 ms without a frame, which ends steering.
// So a hold that would still run RACE_GUARD_HOLD_END_US after the last 0x6B2 is left out: the next one then has the
// bus well inside the steering gate. A hold that starts before the next 0x6B2 is due ends within 17 ms of the last
// and always runs; one that finds a 0x6B2 still waiting behind the last hold's backlog may not. The sender's frame of
// that cycle goes unheld: the receiver reads it as a repeat of ours and keeps our last frame for that one read, never
// the sender's value (our frame still goes out after it; decoded for the PX2G PCM). Never two at-risk cycles in a
// row: a hold after one left out runs whatever the feedback's age.
// The measurement's holds (race_cal.h) are its own and always run. Nothing changes for a car without the frame, nor
// while the EPS sends none (not steering): the guard needs one within the last RACE_GUARD_LIVE_US. That stays above
// the steering gate, so the guard is on for every hold that starts while steering is still allowed; below it, a 0x6B2
// gap between the two would turn the guard off and let holds run while steering still rests on the last frame.
#define RACE_GUARD_ADDR 0x6B2U
#define RACE_GUARD_HOLD_END_US 20000  // a hold must end within this of the last feedback frame
#define RACE_GUARD_LIVE_US 60000      // five periods, past the 48 ms steering gate: the feedback has stopped, the guard is off
#define RACE_GUARD_LATE_US 24000      // a feedback frame this long after the one before is late (two periods)
#define RACE_GUARD_STREAM_US 100000   // a longer gap is the stream stopping, not a gap in it
static bool race_guard_seen = false;     // a feedback frame has come under this mode
static uint32_t race_guard_last = 0U;    // the last one's end on the bus
static bool race_guard_skipped = false;  // the last at-risk cycle went unheld

static void race_guard_reset(void) {
  race_guard_seen = false;
  race_guard_last = 0U;
  race_guard_skipped = false;
}

// A feedback frame (now: its end).
static void race_guard_rx(uint32_t now) {
  if (race_guard_seen) {
    int32_t gap = race_diff(now, race_guard_last);
    if ((gap > 0) && (gap < (int32_t)RACE_GUARD_STREAM_US)) {
      if (gap > (int32_t)RACE_GUARD_LATE_US) {
        race_telemetry.guard_late = race_count16(race_telemetry.guard_late);
      }
      race_telemetry.guard_gap_max = (uint16_t)MAX((uint32_t)gap, (uint32_t)race_telemetry.guard_gap_max);
    }
  }
  race_guard_last = now;
  race_guard_seen = true;
}

// Whether the hold starting now would keep the feedback off the bus too long: it ends past RACE_GUARD_HOLD_END_US
// after the last feedback frame, while that frame is recent enough that the EPS is still sending.
static bool race_guard_blocks(uint32_t now) {
  bool live = race_guard_seen && (race_diff(now, race_guard_last) < (int32_t)RACE_GUARD_LIVE_US);
  return live && !race_cal_active && (race_diff(race_hold_until, race_guard_last) >= (int32_t)RACE_GUARD_HOLD_END_US);
}

// The hold: a hold frame in each hold buffer, so the rest are pending while one is on the bus
// and the interrupt that queues it again may run that many frames late. race_tx_done queues each again until race_hold_until.
// Left out instead when the feedback guard says so (above).
static void race_hold_begin(const RaceSlot *slot, uint32_t now) {
  bool needed = race_hold_needed(slot);
  bool skip = needed && race_guard_blocks(now);
  if (skip && race_guard_skipped) {
    skip = false;  // the at-risk cycle before went unheld: never two in a row
    race_telemetry.guard_kept = race_count16(race_telemetry.guard_kept);
  }
  race_guard_skipped = skip;
  if (!needed) {
    // the receiver has openpilot's command, whichever frame it reads
  } else if (skip) {
    race_telemetry.guard_skips = race_count16(race_telemetry.guard_skips);
  } else {
    CANPacket_t h;
    race_hold_frame(slot, &h);
    race_hold_sent = true;
    race_hold_run = (race_hold_age <= 1U) ? (race_hold_run + 1U) : 1U;
    race_hold_age = 0U;
    // the ceiling: those of a hard brake, the measurement's and other slots' must not keep its next one waiting
    race_hold_load = MIN(race_hold_load + RACE_HOLD_EVERY, 2U * RACE_HOLD_EVERY);
    race_hold_t0 = now;
    race_hold_queued = 0U;
    for (uint8_t i = 0U; i < RACE_HOLD_FRAMES; i++) {
      if (race_hw_send(slot->bus, RACE_BUF_HOLD + i, &h, false)) {
        race_hold_queued += 1U;
      }
    }
    race_telemetry.holds += 1U;
    if (race_hold_cut) {
      race_telemetry.hold_cut = race_count16(race_telemetry.hold_cut);
    }
    race_telemetry.hold_frames += race_hold_queued;
    race_telemetry.hold_t0 = race_hold_t0;
  }
}

// The hold's timer. With a kept frame still to come it waits for that frame (race_keep_rx) until race_hold_latest.
void race_timer_hold(void) {
  const RaceSlot *slot = race_cur_slot;
  bool begin = false;
  uint32_t now = microsecond_timer_get();
  ENTER_CRITICAL();
  if (race_hold_armed && (slot != NULL) && (slot->period_us != 0U)) {
    race_need = race_hold_needed(slot);
    if ((race_keep_wait != 0U) && !race_urgent && !race_hold_deferred && (race_diff(race_hold_latest, now) > RACE_KEEP_ARM_US)) {
      race_hold_deferred = true;
      race_hw_timer_arm(RACE_TIMER_HOLD, race_hold_latest);
    } else {
      if (race_hold_deferred && (race_keep_wait != 0U)) {
        race_telemetry.keep_late = race_count16(race_telemetry.keep_late);
      }
      race_hold_waited = race_hold_deferred;
      race_hold_deferred = false;
      race_hold_armed = false;
      begin = true;
    }
  } else {
    race_hold_armed = false;
  }
  EXIT_CRITICAL();
  if (begin) {
    race_hold_begin(slot, now);
  }
}

// A kept frame left the bus (now: its end; start: its start). It is tracked, and a hold waiting for it starts.
static void race_keep_rx(const RaceSlot *slot, uint8_t k, uint32_t start, uint32_t now) {
  // one that started inside our hold was kept back by it: it says nothing about its sender's schedule
  bool held = (race_diff(start, race_hold_t0) > 0) &&
              (race_hold_sent || (race_diff(start, race_hold_ended) < (int32_t)RACE_KEEP_BACKLOG_US));
  if (!held && race_track_locked(&race_beacon)) {
    int32_t off = race_diff(start, race_track_next(&race_beacon));
    int32_t per = (int32_t)slot->period_us;
    while (off < 0) {
      off += per;
    }
    while (off >= per) {
      off -= per;
    }
    uint32_t at = (uint32_t)off;
    int32_t moved = race_diff(at, race_keep_off[k]);
    if ((race_keep_n[k] == 0U) || (moved < 0) || (moved > (per / 2))) {
      race_keep_off[k] = at;  // earlier, or the first: a frame starts late, never early
    } else {
      race_keep_late[k] = MAX(race_keep_late[k], (uint32_t)moved);
      race_keep_off[k] += (uint32_t)moved / RACE_KEEP_FOLLOW;
    }
    if (race_keep_n[k] < 0xFFFFU) {
      race_keep_n[k] += 1U;
    }
    if ((race_keep_n[k] % RACE_SPREAD_KEEP) == 0U) {
      race_keep_late[k] -= race_keep_late[k] / 4U;  // wears off as the sender's spread does
    }
  }
  bool begin = false;
  ENTER_CRITICAL();
  if (race_diff(start, race_keep_due[k]) > -RACE_KEEP_EARLY_US) {  // not the last cycle's, gone before the plan
    race_keep_got |= (uint8_t)(1U << k);
    race_keep_wait &= (uint8_t)~(1U << k);
  }
  if (race_hold_armed && race_hold_deferred && (race_keep_wait == 0U)) {
    race_hold_waited = true;
    race_hold_deferred = false;
    race_hold_armed = false;
    begin = true;
    race_telemetry.keep_waits = race_count16(race_telemetry.keep_waits);
  }
  EXIT_CRITICAL();
  if (begin) {
    race_hold_begin(slot, now);
  }
}

// The hold frames still pending are dropped: the one on the bus is the last (one that has begun is sent).
static void race_hold_drop(const RaceSlot *slot) {
  for (uint8_t i = 0U; i < RACE_HOLD_FRAMES; i++) {
    if (race_hw_pending(slot->bus, RACE_BUF_HOLD + i)) {
      race_hw_cancel(slot->bus, RACE_BUF_HOLD + i);
    }
  }
}

// A hold frame left the bus: queued again until race_hold_until. The first to leave after that takes the others with
// it. They are pending behind it, and sent one after another they kept the bus RACE_HOLD_FRAMES - 1 frames past the
// end every plan counts on (race_keep_plan, race_guard_blocks, the longest hold): 1 ms more of a hold timed to a read,
// which nothing but the sender's own frame ends, with the receiver's frames and the sender's waiting behind it.
static void race_hold_requeue(uint8_t buf, uint32_t now) {
  const RaceSlot *slot = race_cur_slot;
  if (race_hold_sent && (slot != NULL)) {
    if (race_diff(race_hold_until, now) <= 0) {
      race_hold_drop(slot);
    } else if ((race_hold_queued < RACE_HOLD_QUEUE_MAX) && race_hw_resend(slot->bus, buf)) {
      race_hold_queued += 1U;
      race_telemetry.hold_frames += 1U;
    } else {
      // as many as a hold may send, or the buffer is still busy
    }
  }
}

// No more hold frames: none queued again, and the pending ones dropped.
static void race_hold_end(const RaceSlot *slot, uint32_t now) {
  race_hold_until = now;
  race_hold_ended = now;
  race_hold_drop(slot);
}

// At the sender's frame (start: its start on the bus): the hold, if one ran, is over. Returns
// whether it kept this frame back.
static bool race_hold_stop(const RaceSlot *slot, uint32_t now, uint32_t start, uint32_t dur) {
  bool delayed = false;
  if (race_hold_sent) {
    race_hold_end(slot, now);  // before ours is queued: a hold frame beats it
    // a kept frame due ahead of the sender's that has not gone out is behind it now
    uint32_t caught = race_popcount8(race_keep_risk & (uint8_t)~race_keep_got);
    for (uint32_t i = 0U; i < caught; i++) {
      race_telemetry.keep_caught = race_count16(race_telemetry.keep_caught);
    }
    int32_t since = race_diff(start, race_hold_t0);
    if (race_hold_waited && (since < 0)) {
      // it waited for a kept frame and the sender's frame got the bus first: no miss, ours follows it before the read
      race_telemetry.keep_yields = race_count16(race_telemetry.keep_yields);
    } else if (race_diff(start + dur, race_hold_beacon) <= 0) {
      race_telemetry.hold_misses += 1U;  // the sender's frame got in ahead of the beacon
      if (since > RACE_HOLD_LATE_US) {
        race_telemetry.hold_slips = race_count16(race_telemetry.hold_slips);
      }
      int32_t reach = (int32_t)dur + (int32_t)slot->hold_gap_us;
      if (race_diff(race_hold_beacon, start) > reach) {
        race_telemetry.hold_far = race_count16(race_telemetry.hold_far);
      }
    } else {
      race_telemetry.hold_hits += 1U;
    }
    // A frame that started after this cycle's hold did was kept back by it, by the burst and by
    // whatever else got the bus meanwhile: it says nothing about the sender's schedule.
    delayed = since > 0;
  }
  race_hold_sent = false;
  race_hold_waited = false;
  return delayed;
}

#endif  // BOARD_DRIVERS_RACE_BUS_HOLD_H
