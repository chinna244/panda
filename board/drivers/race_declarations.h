#ifndef BOARD_DRIVERS_RACE_DECLARATIONS_H
#define BOARD_DRIVERS_RACE_DECLARATIONS_H

// The race slot driver's shared declarations (board/drivers/race.h and its parts).

#include "board/drivers/drivers.h"

// Hardware the race uses (race_hw.h on the panda, stubbed by the host tests): dedicated transmit
// buffers that go out ahead of the transmit FIFO by priority, and microsecond timer compares.
#define RACE_BUF_FRAME 0U   // our frame for the slot
#define RACE_BUF_HOLD 1U    // first of RACE_HOLD_FRAMES hold frames
#define RACE_HOLD_FRAMES 2U
#define RACE_BUFS (RACE_BUF_HOLD + RACE_HOLD_FRAMES)
#define RACE_BUF_SHADOW RACE_BUFS  // the shadow slot's copy (race_shadow.h)
#define RACE_TIMER_FIRE 0U  // a delayed fire
#define RACE_TIMER_HOLD 1U  // the start of a hold
bool race_hw_send(uint8_t bus, uint8_t buf, const CANPacket_t *pkt, bool echo);
bool race_hw_resend(uint8_t bus, uint8_t buf);
bool race_hw_pending(uint8_t bus, uint8_t buf);
void race_hw_cancel(uint8_t bus, uint8_t buf);
void race_hw_timer_arm(uint8_t timer, uint32_t at_us);
uint32_t race_hw_errors(uint8_t bus);  // bus errors counted so far

// Called by the hardware side and the USB requests.
void race_timer_fire(void);
void race_timer_hold(void);
void race_tx_done(uint8_t buf, uint32_t now);
void race_probe_set(uint32_t delay_us, uint8_t hold_mode);
void race_probe_skip(uint32_t fires);
void race_reset(void);
uint32_t race_comms(uint8_t request, uint16_t param1, uint8_t *resp);

// What the race is doing, for the race telemetry request (0xa9) and the calibration tool.
typedef struct __attribute__((packed)) {
  uint32_t seq;            // sender frames seen
  uint32_t fires;          // frames built for the slot
  uint32_t holds;          // holds started
  uint32_t hold_hits;      // holds that kept the sender's frame off the bus until the beacon
  uint32_t hold_misses;    // holds the sender's frame beat
  uint32_t sender_start;   // last sender frame: start on the bus (us, panda clock)
  uint32_t sender_end;     // and end
  uint32_t ours_end;       // our last frame's end on the bus
  uint32_t beacon_start;   // last beacon frame start
  uint32_t sender_next;    // earliest predicted start of the sender's next frame
  uint32_t beacon_next;    // predicted start of the next beacon frame
  uint32_t sender_per_q8;  // learned sender period, 1/256 us
  uint32_t beacon_per_q8;
  uint32_t gap_us;         // end of the sender's frame to the end of ours, last cycle
  uint32_t hold_frames;    // hold frames queued
  uint32_t hold_done;      // hold frames that left the bus
  uint32_t bus_errors;     // bus errors seen while a slot was live
  uint32_t hold_t0;        // the last hold: when its timer ran,
  uint32_t hold_last;      // and when its last frame left the bus
  uint8_t hold_due;        // the next sender frame gets a hold
  uint8_t hold_paused;     // holds are off after a bus error
  uint8_t probe;           // calibration overrides active (taken from the padding: older readers stay right)
  uint8_t pad;
} race_telemetry_t;
extern race_telemetry_t race_telemetry;

// The slot of the last frame seen, for the timers (set in race.h's race_rx).
extern const RaceSlot *race_cur_slot;

#endif  // BOARD_DRIVERS_RACE_DECLARATIONS_H
