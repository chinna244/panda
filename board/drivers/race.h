#ifndef BOARD_DRIVERS_RACE_H
#define BOARD_DRIVERS_RACE_H

// Racing a stock sender for its next counter value (opendbc safety, RaceSlot). openpilot's
// approved frame for the slot is held here instead of being queued. delay_us after the sender's
// own frame the safety mode builds the frame to send from the two; the receiver takes it and drops
// the sender's next frame as a repeat. openpilot's frame starts a race only while younger than
// max_age_us. An older one is offered to the mode (with its age) only while the race is unbroken,
// so the mode can hand back gently instead of letting the sender's own command jump in; once a
// cycle builds nothing, only a fresh frame races again. The sent frame comes back to openpilot as
// its TX echo. A mode without a slot changes nothing here.
// For a safety review: SAFETY.md at the root of opendbc (what the race does, and what looks off).
//
// Arbitration hold (slot period_us != 0). A receiver that does not check each frame as it arrives
// but reads the newest one on its own schedule (the Mitsubishi Mazda PCM: once per 20 ms) can read
// after the sender's frame and before ours. It then sees the sender's frame, a repeat, and keeps
// its last value for that read; the two clocks drift, so the read sits there for seconds. That
// receiver's read falls inside a burst of its own frames, which its periodic frame (the beacon)
// starts and which beats the sender's frame onto the bus. So a sender frame due after the beacon
// is kept past the read by the burst alone. Only one that would get in just ahead of the beacon,
// with the burst then between it and ours, needs help: the panda tracks both schedules and holds
// the bus from just before that sender frame until the beacon is seen, with a hold frame always
// pending whose extended ID wins arbitration against the sender, loses to every frame that would
// beat the sender anyway, and that no receiver accepts. The receiver then reads our previous
// frame, and the sender's frame and ours follow the burst.
//
// Files: this one holds openpilot's frame and fires the race frame (racing, below); race_timing.h
// measures frames and tracks schedules; race_bus_hold.h is the arbitration hold, and the guard that leaves one
// out for the angle EPS's feedback; race_shadow.h the shadow slot; race_cal.h measures the receiver's read before
// the race is used, and race_read.h finds it from a race being lost; race_hw.h the
// FDCAN side; race_declarations.h what they share.

#include "board/drivers/drivers.h"
#include "board/drivers/race_declarations.h"
#include "board/drivers/race_timing.h"
#include "board/drivers/race_bus_hold.h"
#include "board/drivers/race_read.h"
#include "board/drivers/race_cal.h"
#include "board/drivers/race_shadow.h"

race_telemetry_t race_telemetry;
const RaceSlot *race_cur_slot = NULL;

static CANPacket_t race_op;
static uint32_t race_op_ts = 0U;
static bool race_op_held = false;
// openpilot's held frame has been seen past max_age_us: its age never reads young again, even
// once the microsecond timer wraps
static bool race_op_stale = false;

static CANPacket_t race_fire_stock;           // the sender's frame a delayed fire builds from
static bool race_fire_pending = false;
static bool race_live = false;                // the last fire built a frame
static bool race_fire_cal = false;            // the measurement placed this cycle's frame: its gap is not the race's
static bool race_fire_held = false;           // a hold kept this cycle's sender frame back: its gap is not what a hold has to cover

// How long after the sender's frame ours ended with no hold in the cycle: what hold_gap_us has to cover. On a free bus
// ours follows at once; every frame with a lower ID that is pending goes first. Counted, so a fleet's drives say how
// long those trains get on each car.
#define RACE_GAP_1_US 1000U
#define RACE_GAP_2_US 2000U
static void race_gap_count(const RaceSlot *slot, uint32_t gap_us) {
  race_telemetry.gap_free += 1U;
  if (gap_us > RACE_GAP_1_US) {
    race_telemetry.gap_1ms = race_count16(race_telemetry.gap_1ms);
  }
  if (gap_us > RACE_GAP_2_US) {
    race_telemetry.gap_2ms = race_count16(race_telemetry.gap_2ms);
  }
  if (gap_us > slot->hold_gap_us) {
    race_telemetry.gap_over = race_count16(race_telemetry.gap_over);
  }
}

// ---- racing

static bool race_is(const RaceSlot *slot, const CANPacket_t *msg, uint8_t bus_number, uint32_t addr) {
  return (slot != NULL) && (addr != 0U) && (msg->extended == 0U) && (msg->addr == addr) && (bus_number == slot->bus);
}

// can_send: true when the frame was held for the slot, so it is not queued.
static bool race_hold(const RaceSlot *slot, const CANPacket_t *to_push, uint8_t bus_number) {
  bool held = race_is(slot, to_push, bus_number, (slot != NULL) ? slot->addr : 0U);
  if (held) {
    ENTER_CRITICAL();
    race_op = *to_push;
    race_op_ts = microsecond_timer_get();
    race_op_held = true;
    race_op_stale = false;
    if (slot->hold_on_change != 0) {
      race_want = slot->value(to_push);
    }
    EXIT_CRITICAL();
  }
  return held;
}

// Builds and sends the race frame from the sender's frame and openpilot's held one.
static void race_fire(const RaceSlot *slot, const CANPacket_t *stock, uint32_t now) {
  bool built = false;
  uint32_t op_age = get_ts_elapsed(now, race_op_ts);
  if (race_op_stale || (op_age >= slot->max_age_us)) {
    race_op_stale = true;
    if (op_age < slot->max_age_us) {
      op_age = slot->max_age_us;
    }
  }
  if (race_op_held && (race_live || !race_op_stale)) {
    CANPacket_t out = *stock;
    mpu_safety_open();
    built = safety_race_build(stock, &race_op, op_age, &out);
    mpu_safety_close();
    if (built) {
      out.returned = 0U;
      out.rejected = 0U;
      out.bus = slot->bus;
      can_set_checksum(&out);
      if (!race_hw_send(slot->bus, RACE_BUF_FRAME, &out, true)) {
        can_send(&out, slot->bus, true);
      }
      race_telemetry.fires += 1U;
      race_read_sent(slot, &out);
    }
  }
  if (!built) {
    race_read_restart();
  }
  race_live = built;
}

// The delayed-fire timer.
void race_timer_fire(void) {
  if ((race_cur_slot != NULL) && race_fire_pending) {
    race_fire_pending = false;
    // one the measurement placed late is not sent once that has ended: there is nothing left to learn from it
    if (!race_fire_cal || race_cal_active) {
      race_fire(race_cur_slot, &race_fire_stock, microsecond_timer_get());
      if (race_fire_cal) {
        race_cal_guard_arm();
      }
    }
  } else if (race_cur_slot != NULL) {
    race_cal_guard_fire(race_cur_slot);
  } else {
    // no slot
  }
}

// A race buffer's frame left the bus.
void race_tx_done(uint8_t buf, uint32_t now) {
  if (buf == RACE_BUF_FRAME) {
    race_telemetry.ours_end = now;
    race_telemetry.gap_us = now - race_telemetry.sender_end;
    if (race_live && !race_fire_cal && (race_telemetry.gap_us < 0xFFFFU) && (race_telemetry.gap_us > race_telemetry.gap_max)) {
      race_telemetry.gap_max = (uint16_t)race_telemetry.gap_us;
    }
    if (race_live && !race_fire_cal && !race_fire_held && (race_cur_slot != NULL) && !race_cur_slot->probe &&
        (race_cur_slot->period_us != 0U)) {
      race_gap_count(race_cur_slot, race_telemetry.gap_us);
    }
    if (race_cur_slot != NULL) {
      race_read_done(race_cur_slot, race_telemetry.sender_end, now);
      race_cal_done(race_telemetry.sender_end, now);
    }
  } else if ((buf >= RACE_BUF_HOLD) && (buf < RACE_BUFS)) {
    race_telemetry.hold_done += 1U;
    race_telemetry.hold_last = now;
    race_hold_requeue(buf, now);
  } else if (buf == RACE_BUF_SHADOW) {
    shadow_tx_done(now);
  } else {
    // not a race buffer
  }
}

// The sender's frame: fire (at once, or on the timer), then track its schedule and plan the next
// hold. Firing comes first so nothing else queues ahead of ours meanwhile.
static void race_rx_sender(const RaceSlot *slot, const CANPacket_t *rx, uint8_t bus_number, uint32_t now) {
  uint32_t dur = race_frame_us(rx, bus_number);
  if (race_hold_armed && race_hold_deferred) {
    race_telemetry.keep_yields = race_count16(race_telemetry.keep_yields);  // it waited for a kept frame: ours follows
  }
  race_hold_armed = false;
  race_hold_deferred = false;
  bool delayed = race_hold_stop(slot, now, now - dur, dur);
  bool fire = true;
  uint32_t delay_us = race_cal_sender(slot, rx, now, dur, &fire);
  race_fire_cal = race_cal_active;  // as placed: a late one may fire, and be done, after the measurement has ended
  race_fire_held = delayed;
  if (!fire) {
    // one the receiver ignores, with nothing to measure: left alone
    race_fire_pending = false;
    race_live = false;
    race_read_restart();
  } else if ((delay_us == 0U) || (slot->period_us == 0U)) {
    race_fire_pending = false;
    race_fire(slot, rx, now);
  } else {
    race_fire_stock = *rx;
    race_fire_pending = true;
    race_hw_timer_arm(RACE_TIMER_FIRE, now + delay_us);
  }
  race_sender_dur = dur;
  race_telemetry.seq += 1U;
  race_telemetry.sender_start = now - dur;
  race_telemetry.sender_end = now;
  if (slot->period_us != 0U) {
    // a frame the hold kept back says nothing about the sender's schedule
    race_track_update(&race_sender, now - dur, !delayed, slot->period_us);
    race_telemetry.sender_per_q8 = race_sender.per_q8;
    race_telemetry.sender_early = (uint16_t)race_sender.early;
    race_telemetry.sender_jitter = (uint16_t)race_sender.late;
    race_hold_errors(slot);  // every sender frame, raced or not: the pause and the error memory run in time
  }
  if (fire && !race_fire_pending && race_fire_cal) {
    race_cal_guard_arm();
  }
  if ((slot->period_us != 0U) && (race_live || race_fire_pending)) {
    race_hold_plan(slot, now);
  } else {
    race_hold_armed = false;
    race_telemetry.hold_due = 0U;
  }
  if (!race_hold_armed) {
    race_guard_skipped = false;  // the next cycle is not at risk: a hold left out before it is no longer the last
  }
}

// set_safety_mode: back to power-up, so nothing learned or held under the old mode carries over.
void race_reset(void) {
  race_fire_cal = false;
  race_fire_held = false;
  ENTER_CRITICAL();
  (void)memset(&race_sender, 0, sizeof(race_sender));
  (void)memset(&race_beacon, 0, sizeof(race_beacon));
  (void)memset(&race_telemetry, 0, sizeof(race_telemetry));
  race_op_held = false;
  race_op_stale = false;
  shadow_op_held = false;
  shadow_pending = false;
  race_live = false;
  race_fire_pending = false;
  race_hold_armed = false;
  race_hold_sent = false;
  race_hold_to_beacon = true;
  race_read_reset();
  race_cal_reset();
  race_sender_dur = 0U;
  race_hold_queued = 0U;
  race_hold_pause = 0U;
  race_errors_known = false;
  race_error_age = RACE_ERROR_WINDOW;
  race_error_n = 0U;
  race_guard_reset();
  race_keep_reset();
  EXIT_CRITICAL();
}

// can_rx, for every frame received on any bus.
static void race_rx(const RaceSlot *slot, const CANPacket_t *rx, uint8_t bus_number) {
  race_cur_slot = slot;
  if (slot != NULL) {
    uint32_t now = microsecond_timer_get();
    race_telemetry.probe = slot->probe ? 1U : 0U;
    for (uint8_t k = 0U; (slot->period_us != 0U) && (k < RACE_KEEPS); k++) {
      if (race_is(slot, rx, bus_number, slot->keep_addrs[k])) {
        race_keep_rx(slot, k, now - race_frame_us(rx, bus_number), now);  // and on: one may be the echo too
      }
    }
    if (race_is(slot, rx, bus_number, slot->addr)) {
      race_rx_sender(slot, rx, bus_number, now);
    } else if ((slot->period_us != 0U) && race_is(slot, rx, bus_number, slot->beacon_addr)) {
      uint32_t start = now - race_frame_us(rx, bus_number);
      if (race_hold_sent && race_hold_to_beacon) {
        race_hold_end(slot, now);  // the burst has the bus from here, and no hold frame follows it
      }
      race_track_update(&race_beacon, start, true, slot->period_us);
      race_telemetry.beacon_start = start;
      race_telemetry.beacon_next = race_track_next(&race_beacon);
      race_telemetry.beacon_per_q8 = race_beacon.per_q8;
    } else if ((slot->period_us != 0U) && race_is(slot, rx, bus_number, RACE_GUARD_ADDR)) {
      race_guard_rx(now);
    } else if ((slot->echo_addr != 0U) && race_is(slot, rx, bus_number, slot->echo_addr)) {
      race_read_echo(slot, rx);
      race_cal_echo(slot, rx);
    } else {
      // not the slot's
    }
  } else {
    race_live = false;
    race_hold_armed = false;
    race_fire_pending = false;
  }
}

// The race's USB control requests (main_comms.h); returns the response length.
//   0xa9: telemetry, from byte param1
//   0xad: the receiver's read as measured on an earlier drive: param1 us after the beacon; param2's low byte its
//         kind (RACE_READ_*), the high byte how far either side it may be, in 8 us
uint32_t race_comms(uint8_t request, uint16_t param1, uint16_t param2, uint8_t *resp) {
  uint32_t resp_len = 0U;
  if (request == 0xa9U) {
    if (param1 < sizeof(race_telemetry)) {
      resp_len = MIN(sizeof(race_telemetry) - param1, USBPACKET_MAX_SIZE);
      (void)memcpy(resp, &((uint8_t *)&race_telemetry)[param1], resp_len);
    }
  } else if (request == 0xadU) {
    race_cal_seed(param1, (uint8_t)(param2 & 0xFFU), ((uint32_t)param2 >> 8U) * 8U);
  } else {
    // not the race's
  }
  return resp_len;
}

#endif  // BOARD_DRIVERS_RACE_H
