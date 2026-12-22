#ifndef BOARD_DRIVERS_RACE_DECLARATIONS_H
#define BOARD_DRIVERS_RACE_DECLARATIONS_H

// The race slot driver's shared declarations (board/drivers/race.h and its parts).

#include "board/drivers/drivers.h"

// Hardware the race uses (race_hw.h on the panda, stubbed by the host tests): dedicated transmit
// buffers that go out ahead of the transmit FIFO by priority, and microsecond timer compares.
#define RACE_BUF_FRAME 0U   // our frame for the slot
#define RACE_BUF_HOLD 1U    // first of RACE_HOLD_FRAMES hold frames
// Four, so a hold frame is still pending when the interrupt that queues one again runs late by up to three
// frames' time (0.7 ms): with two, the sender's frame got the bus mid-hold (owner's car, drive 000001f9).
#define RACE_HOLD_FRAMES 4U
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
void race_cal_seed(uint32_t phase_us, uint8_t kind, uint32_t half_us);
uint32_t race_comms(uint8_t request, uint16_t param1, uint16_t param2, uint8_t *resp);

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
  uint8_t read;            // where the hold takes the receiver's read to be (RACE_READ_*, race_bus_hold.h); was padding
  // appended: older readers take the first 80 bytes
  uint32_t read_moves;     // times a lost race moved it (race_read.h)
  uint32_t read_phase;     // RACE_READ_TIMED: the read, us after the beacon's start
  uint8_t cal_state;       // the measurement of the read (RACE_CAL_*, race_cal.h); 0 on a slot with no echo
  uint8_t cal_source;      // where the read in use came from (RACE_CAL_SRC_*)
  uint8_t cal_why;         // why the measurement last started over or gave up (RACE_CAL_WHY_*)
  uint8_t cal_tries;       // measurements started
  uint32_t cal_lo;         // what the measurement bounded the read to: from this long after the beacon's start,
  uint32_t cal_width;      // over this many us
  uint16_t cal_steps;      // placements of our frame it took
  uint8_t cal_lag;         // the most sender frames from a placement to the echo that answered it
  uint8_t cal_seen;        // a placement of ours lost the read: the receiver does read on its own clock
  // appended again: readers of 104 bytes stay right
  uint8_t cal_renew;       // echo frames from one renewal of the echoed value to the next, as measured
  uint8_t cal_runs;        // measurements ended under this mode, with an answer or without: one a stop
  uint16_t read_over;      // how long after a timed read its hold ends, us: longer once the read was seen to come late (0: older firmware)
  // appended: what a drive did, for whoever asks whether a sender's frame got through (readers of 108 bytes stay right)
  uint32_t echo_frames;    // the receiver's echoes judged while racing,
  uint32_t echo_stale;     // and those that showed none of our last frames
  uint16_t hold_slips;     // hold_misses where the sender's frame got the bus between two hold frames (the rest: it was there first)
  uint16_t sender_early;   // us the sender's frame has started ahead of its predicted earliest start,
  uint16_t sender_jitter;  // and after it, unheld: the larger is added to the hold's lead
  uint16_t gap_max;        // the longest our frame has ended after the sender's while racing, us
  uint16_t hold_cut;       // holds started later than planned to stay within the longest hold
  uint16_t hold_lead;      // us ahead of the sender's earliest start the last hold was planned to start
  uint16_t hold_span_max;  // the longest hold planned, us
  uint16_t hold_far;       // hold_misses where the sender's frame started further ahead of the beacon than a hold is for (hold_gap_us)
  // appended: the feedback guard (race_bus_hold.h; readers of 132 bytes stay right)
  uint16_t guard_skips;    // holds left out so the angle EPS's feedback could get through
  uint16_t guard_kept;     // holds the guard wanted left out but ran: the at-risk cycle before went unheld
  uint16_t guard_late;     // feedback frames more than RACE_GUARD_LATE_US after the one before
  uint16_t guard_gap_max;  // the longest gap between two feedback frames, us (a stream stopped for longer is not one)
  // appended, so readers of the 140 bytes before stay right: frames a hold keeps in their place (slot keep_addrs)
  uint16_t keep_waits;     // holds started once the kept frames due ahead of them had gone out, not on the timer
  uint16_t keep_late;      // holds started at the latest with a kept frame still to come
  uint16_t keep_caught;    // kept frames a hold kept back (due inside it, not out before it started)
  uint16_t keep_yields;    // holds left out: the sender's frame came while one waited for a kept frame (ours followed)
  // appended, so readers of the 148 bytes before stay right: what hold_gap_us has to cover, and what the last measurement said
  uint32_t gap_free;       // raced cycles with the sender's frame not kept back by a hold: of those, our frame ended
  uint16_t gap_1ms;        // over 1 ms after the sender's,
  uint16_t gap_2ms;        // over 2 ms,
  uint16_t gap_over;       // and over hold_gap_us, further than a hold reaches for
  uint8_t cal_answer;      // the last measurement's answer, RACE_READ_* + 1 (0: none under this mode yet)
  uint8_t cal_pending;     // it is not the read in use: an answer on none of the slot's reads moves the hold only once the next agrees (race_cal.h)
  // appended, so readers of the 160 bytes before stay right: the shadow slot's copy (race_shadow.h). Until it has left
  // the bus the sender's frame is the newest a receiver has, so this is how long a cycle the dash can show the radar's lead
  uint32_t shadow_sent;    // copies that followed the sender's frame onto the bus,
  uint32_t shadow_us;      // and how long after its end theirs came, us, summed (the mean: over shadow_sent)
  uint16_t shadow_1ms;     // of those, over 1 ms after,
  uint16_t shadow_2ms;     // and over 2 ms
  uint16_t shadow_max;     // the longest, us
  uint16_t shadow_lost;    // copies not sent: the one before was still pending at the sender's next frame
} race_telemetry_t;
#define RACE_CAL_NONE 0U     // nothing to measure: the slot names no echo
#define RACE_CAL_NEEDED 1U   // not measured: starts on the sender's next frame the receiver ignores
#define RACE_CAL_SWEEP 2U    // measuring
#define RACE_CAL_DONE 3U     // the read in use is measured, at the last stop
#define RACE_CAL_FAILED 4U   // given up at this stop: the hold is as it was, and race_read.h the backstop
#define RACE_CAL_SRC_NONE 0U
#define RACE_CAL_SRC_MEASURED 1U
#define RACE_CAL_SRC_SEED 2U   // handed over by openpilot (request 0xad)
#define RACE_CAL_SRC_ECHO 3U   // moved by a lost race (race_read.h)
#define RACE_CAL_WHY_NONE 0U
#define RACE_CAL_WHY_NO_ECHO 1U       // the echo does not follow our frames
#define RACE_CAL_WHY_INCONSISTENT 2U  // two placements disagreed
#define RACE_CAL_WHY_UNRESOLVED 3U    // the read could not be bounded closely enough
#define RACE_CAL_WHY_INTERRUPTED 4U   // the receiver stopped ignoring the frames, or openpilot stopped asking
extern race_telemetry_t race_telemetry;

// The slot of the last frame seen, for the timers (set in race.h's race_rx).
extern const RaceSlot *race_cur_slot;

#endif  // BOARD_DRIVERS_RACE_DECLARATIONS_H
