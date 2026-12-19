#ifndef BOARD_DRIVERS_RACE_SHADOW_H
#define BOARD_DRIVERS_RACE_SHADOW_H

// Part of the race slot driver (board/drivers/race.h).

#include "board/drivers/race_declarations.h"


// openpilot's last frame for the shadow slot
static CANPacket_t shadow_op;
static uint32_t shadow_op_ts = 0U;
static bool shadow_op_held = false;
// the copy on its way: when the sender's frame it follows ended
static uint32_t shadow_sender_end = 0U;
static bool shadow_pending = false;

// ---- shadowing
//
// A stock frame with no counter (opendbc safety, ShadowSlot) cannot be raced: the receiver takes
// every copy. openpilot's approved frame for the slot is kept here instead of queued, and right
// after each of the sender's frames the safety mode builds a copy from the two, which goes out of
// its own dedicated buffer: ahead of the transmit FIFO, so the sender's frame is the newest on the
// bus only for as long as ours takes to win it. A copy still pending when the sender's next frame
// comes is not replaced. A mode without a slot changes nothing here.

static bool shadow_is(const ShadowSlot *slot, const CANPacket_t *msg, uint8_t bus_number) {
  return (slot != NULL) && (msg->extended == 0U) && (msg->addr == slot->addr) && (bus_number == slot->bus);
}

// can_send: true when the frame was kept for the slot, so it is not queued.
static bool shadow_hold(const ShadowSlot *slot, const CANPacket_t *to_push, uint8_t bus_number) {
  bool held = shadow_is(slot, to_push, bus_number);
  if (held) {
    ENTER_CRITICAL();
    shadow_op = *to_push;
    shadow_op_ts = microsecond_timer_get();
    shadow_op_held = true;
    EXIT_CRITICAL();
  }
  return held;
}

// can_rx, for every frame received on any bus: the sender's frame for the slot is followed by the copy.
static void shadow_rx(const ShadowSlot *slot, const CANPacket_t *rx, uint8_t bus_number) {
  if (slot == NULL) {
    shadow_op_held = false;
  } else if (shadow_op_held && shadow_is(slot, rx, bus_number)) {
    uint32_t op_age = get_ts_elapsed(microsecond_timer_get(), shadow_op_ts);
    if (op_age >= slot->max_age_us) {
      shadow_op_held = false;  // forgotten until openpilot's next, before the timer can wrap
    } else {
      CANPacket_t out = *rx;
      mpu_safety_open();
      bool built = safety_shadow_build(rx, &shadow_op, op_age, &out);
      mpu_safety_close();
      if (built) {
        uint32_t now = microsecond_timer_get();
        if (race_hw_send(slot->bus, RACE_BUF_SHADOW, &out, true)) {
          shadow_sender_end = now;
          shadow_pending = true;
        } else {
          race_telemetry.shadow_lost = race_count16(race_telemetry.shadow_lost);
        }
      }
    }
  } else {
    // not the slot's, or nothing asked for
  }
}

// The copy left the bus: counted by how long the sender's frame was the newest (race_tx_done).
static void shadow_tx_done(uint32_t now) {
  if (shadow_pending) {
    uint32_t us = get_ts_elapsed(now, shadow_sender_end);
    shadow_pending = false;
    race_telemetry.shadow_sent += 1U;
    race_telemetry.shadow_us += us;
    if (us > 1000U) {
      race_telemetry.shadow_1ms = race_count16(race_telemetry.shadow_1ms);
    }
    if (us > 2000U) {
      race_telemetry.shadow_2ms = race_count16(race_telemetry.shadow_2ms);
    }
    race_telemetry.shadow_max = (uint16_t)MAX(MIN(us, 0xFFFFU), (uint32_t)race_telemetry.shadow_max);
  }
}

#endif  // BOARD_DRIVERS_RACE_SHADOW_H
