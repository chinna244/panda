#ifndef BOARD_DRIVERS_RACE_PROBE_H
#define BOARD_DRIVERS_RACE_PROBE_H

// Part of the race slot driver (board/drivers/race.h).

#include "board/drivers/race_declarations.h"

// Parked calibration of the race (MAZDA_PARAM_RACE_PROBE; set only by pandad for openpilot's Radar
// race test, never by a car interface) and the USB requests
// 0xa9-0xad: telemetry, the overrides, which change only timing and only while the mode's slot
// allows probing, and the read measured on an earlier drive (race_cal.h).

// Calibration overrides (0xaa/0xab/0xac), honoured only while the mode's slot allows them (probe).
typedef struct {
  bool active;
  uint32_t delay_us;   // fire this long after the sender's frame ends
  uint8_t hold_mode;   // 0: as the slot says, 1: never
  uint32_t skip;       // build nothing for this many sender frames (a missed race frame)
} race_probe_t;
static race_probe_t race_probe = {.active = false, .delay_us = 0U, .hold_mode = 0U, .skip = 0U};

// 0xaa/0xab: calibration overrides. Ignored unless the current mode's slot allows them.
void race_probe_set(uint32_t delay_us, uint8_t hold_mode) {
  mpu_safety_open();
  const RaceSlot *slot = safety_race_slot();
  mpu_safety_close();
  if ((slot != NULL) && slot->probe) {
    race_probe.delay_us = MIN(delay_us, slot->period_us);
    race_probe.hold_mode = MIN(hold_mode, 1U);
    race_probe.active = true;
  } else {
    race_probe.active = false;
  }
}

// 0xac: the next fires build nothing, as when a race frame is missed. Only with the overrides on.
void race_probe_skip(uint32_t fires) {
  if (race_probe.active) {
    race_probe.skip = MIN(fires, 50U);
  }
}

// The race's USB control requests (main_comms.h); returns the response length.
//   0xa9: telemetry, from byte param1
//   0xaa: probe: fire param1 us after the stock frame. Only while the safety mode's slot allows probing.
//   0xab: probe: hold as the slot says (0) or never (1)
//   0xac: probe: build nothing for the next param1 stock frames (a missed race frame)
//   0xad: the receiver's read as measured on an earlier drive: param1 us after the beacon; param2's low byte its
//         kind (RACE_READ_*), the high byte how far either side it may be, in 8 us
uint32_t race_comms(uint8_t request, uint16_t param1, uint16_t param2, uint8_t *resp) {
  uint32_t resp_len = 0U;
  if (request == 0xa9U) {
    if (param1 < sizeof(race_telemetry)) {
      resp_len = MIN(sizeof(race_telemetry) - param1, USBPACKET_MAX_SIZE);
      (void)memcpy(resp, &((uint8_t *)&race_telemetry)[param1], resp_len);
    }
  } else if (request == 0xaaU) {
    race_probe_set(param1, race_probe.hold_mode);
  } else if (request == 0xabU) {
    race_probe_set(race_probe.delay_us, (uint8_t)MIN(param1, 1U));
  } else if (request == 0xacU) {
    race_probe_skip(param1);
  } else if (request == 0xadU) {
    race_cal_seed(param1, (uint8_t)(param2 & 0xFFU), ((uint32_t)param2 >> 8U) * 8U);
  } else {
    // not the race's
  }
  return resp_len;
}

#endif  // BOARD_DRIVERS_RACE_PROBE_H
