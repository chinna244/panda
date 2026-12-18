#ifndef BOARD_DRIVERS_RACE_TIMING_H
#define BOARD_DRIVERS_RACE_TIMING_H

// Part of the race slot driver (board/drivers/race.h).

#include "board/drivers/race_declarations.h"

// When frames are on the bus: a frame's exact length in bits, and the tracked schedules of the
// periodic sender and the beacon that the bus hold (race_bus_hold.h) plans from.

// ---- exact frame length on the bus

typedef struct {
  uint16_t crc;
  uint8_t run_bit;
  uint8_t run_len;
  uint32_t bits;
} RaceBits;

static void race_bit(RaceBits *b, uint32_t bit, bool crc) {
  if (crc) {
    uint32_t next = ((((uint32_t)b->crc) >> 14U) & 1U) ^ bit;
    b->crc = (uint16_t)((((uint32_t)b->crc) << 1U) & 0x7FFFU);
    if (next != 0U) {
      b->crc ^= 0x4599U;
    }
  }
  b->bits += 1U;
  if (bit == (uint32_t)b->run_bit) {
    b->run_len += 1U;
  } else {
    b->run_bit = (uint8_t)bit;
    b->run_len = 1U;
  }
  if (b->run_len == 5U) {  // a stuff bit of the opposite level starts the next run
    b->bits += 1U;
    b->run_bit = (uint8_t)(bit ^ 1U);
    b->run_len = 1U;
  }
}

static void race_bits(RaceBits *b, uint32_t value, uint32_t count, bool crc) {
  for (uint32_t i = count; i > 0U; i--) {
    race_bit(b, (value >> (i - 1U)) & 1U, crc);
  }
}

// Classic CAN data frame length in bits, stuff bits included, SOF to the end of EOF.
static uint32_t race_frame_bits(const CANPacket_t *p) {
  RaceBits b = {.crc = 0U, .run_bit = 2U, .run_len = 0U, .bits = 0U};
  uint32_t len = GET_LEN(p);
  race_bit(&b, 0U, true);  // SOF
  if (p->extended != 0U) {
    race_bits(&b, (p->addr >> 18U) & 0x7FFU, 11U, true);
    race_bits(&b, 3U, 2U, true);  // SRR, IDE
    race_bits(&b, p->addr & 0x3FFFFU, 18U, true);
    race_bits(&b, 0U, 3U, true);  // RTR, r1, r0
  } else {
    race_bits(&b, p->addr & 0x7FFU, 11U, true);
    race_bits(&b, 0U, 3U, true);  // RTR, IDE, r0
  }
  race_bits(&b, p->data_len_code, 4U, true);
  for (uint32_t i = 0U; i < len; i++) {
    race_bits(&b, p->data[i], 8U, true);
  }
  race_bits(&b, b.crc, 15U, false);
  return b.bits + 10U;  // CRC delimiter, ACK slot and delimiter, EOF
}

static uint32_t race_frame_us(const CANPacket_t *p, uint8_t bus) {
  uint32_t speed = bus_config[bus].can_speed;  // kbps * 10
  uint32_t bit_ns = (speed > 0U) ? (10000000U / speed) : 2000U;
  return ((race_frame_bits(p) * bit_ns) + 999U) / 1000U;
}

// signed difference of two microsecond timestamps (a - b)
static int32_t race_diff(uint32_t a, uint32_t b) {
  uint32_t d = a - b;
  int32_t r;
  if (d >= 0x80000000U) {
    uint32_t m = 0xFFFFFFFFU - d;
    r = -(int32_t)m - 1;
  } else {
    r = (int32_t)d;
  }
  return r;
}

// ---- schedule tracking

// One periodic sender's next start, from its recent frames' starts on the bus. A frame only ever
// starts late (its sender's task, then a busy bus), so the prediction is the earliest of the last
// RACE_TRACK_N starts carried forward by the period. The window is short, so a frame that sits on
// the sender's release for many cycles (two clocks drifting slowly past each other) sets the
// prediction while it lasts: the sender then gets the bus when that frame ends. The period starts
// at the nominal one and is learned from the prediction's own drift over RACE_PER_SPAN frames;
// carried a few periods, its error costs well under a microsecond.
#define RACE_TRACK_N 16U
#define RACE_TRACK_LOCKED 32U
#define RACE_PER_SPAN 1024U       // frames between period measurements at first
#define RACE_PER_SPAN_LONG 4096U  // and once it is learned, so a held-back end skews it less
#define RACE_PER_PPM_MAX 1000U  // a learned period this far off the nominal one is not taken
typedef struct {
  uint32_t start[RACE_TRACK_N];
  uint32_t index[RACE_TRACK_N];  // each start's frame number
  uint32_t n;       // the last frame's number
  uint32_t last;    // and its start
  uint32_t head;
  uint32_t count;   // starts stored
  uint32_t seen;    // frames since the last resync
  uint32_t per_q8;  // the period, 1/256 us
  uint32_t snap_n;  // the prediction at frame snap_n was snap_at, for learning the period
  uint32_t snap_at;
  bool snap;
  uint32_t learned;  // periods taken
  uint32_t rejects;  // spans in a row that disagreed, all in one direction
  bool reject_up;
  uint32_t early;   // us an unheld frame has started ahead of the prediction's earliest, and
  uint32_t late;    // after it: how far off the bus has been seen to put the prediction (race_track_spread)
  uint32_t spread_age;
} RaceTrack;

static uint32_t race_track_ahead(const RaceTrack *t, uint32_t frames) {
  return (uint32_t)((((uint64_t)frames * t->per_q8) + 128U) >> 8U);
}

// the predicted start of frame number m (m > n)
static uint32_t race_track_at(const RaceTrack *t, uint32_t m) {
  uint32_t best = t->last + race_track_ahead(t, m - t->n);
  int32_t best_off = 0x7FFFFFFF;
  for (uint32_t i = 0U; i < t->count; i++) {
    uint32_t p = t->start[i] + race_track_ahead(t, m - t->index[i]);
    int32_t off = race_diff(p, t->last);
    if (off < best_off) {
      best_off = off;
      best = p;
    }
  }
  return best;
}

// How far the prediction may be late because the period is not exact: the starts it rests on are
// old when the hold has kept the sender back for many frames in a row (its held frames say nothing
// about its schedule). Until the period is learned it may be as far off as two crystals allow.
#define RACE_EXTRAP_RAW_Q8 512U   // 2 us a frame, 100 ppm of 20 ms: nominal period
#define RACE_EXTRAP_Q8 64U        // 1/4 us, 12 ppm: after the first short spans
#define RACE_EXTRAP_FINE_Q8 16U   // 1/16 us, 3 ppm: after long spans (learned within ~2.5 ppm)
#define RACE_SLACK_MAX_US 1500U   // past this the schedule is lost
static uint32_t race_track_slack(const RaceTrack *t) {
  uint32_t newest = RACE_TRACK_N;
  if (t->count > 0U) {
    newest = t->n + 1U - t->index[(t->head + RACE_TRACK_N - 1U) % RACE_TRACK_N];
  }
  uint32_t frames = (newest > RACE_TRACK_N) ? (newest - RACE_TRACK_N) : 0U;
  uint32_t per_frame = RACE_EXTRAP_FINE_Q8;
  if (t->learned < 2U) {
    per_frame = RACE_EXTRAP_RAW_Q8;
  } else if (t->learned < 4U) {
    per_frame = RACE_EXTRAP_Q8;
  } else {
    // learned over long spans
  }
  return (MIN(frames, 0xFFFFU) * per_frame) >> 8U;
}

static uint32_t race_track_next(const RaceTrack *t) {
  return race_track_at(t, t->n + 1U);
}

// The earliest its next frame is expected to start.
static uint32_t race_track_earliest(const RaceTrack *t) {
  return race_track_next(t) - race_track_slack(t);
}

static bool race_track_locked(const RaceTrack *t) {
  return (t->seen >= RACE_TRACK_LOCKED) && (t->count >= 4U) && (race_track_slack(t) < RACE_SLACK_MAX_US);
}

// The period is learned from where the prediction lands RACE_PER_SPAN frames apart, each end
// resting on a frame that was not held back (a span the hold kept the sender back throughout only
// measures the period it was carried by). A span the sender spent held back by a slowly drifting
// frame measures that frame's clock instead, so a period more than RACE_PER_CLOSE_PPM off the learned
// one is taken only once RACE_PER_REJECTS spans in a row agree it moved the same way.
#define RACE_PER_REJECTS 3U
#define RACE_PER_CLOSE_PPM 20U
static void race_track_learn(RaceTrack *t, uint32_t period_us) {
  uint32_t newest = t->n - t->index[(t->head + RACE_TRACK_N - 1U) % RACE_TRACK_N];
  if ((t->count == RACE_TRACK_N) && (newest == 0U)) {
    uint32_t span_frames = (t->learned < 2U) ? RACE_PER_SPAN : RACE_PER_SPAN_LONG;
    if (!t->snap || ((t->n - t->snap_n) > (2U * span_frames))) {
      t->snap = true;
      t->snap_n = t->n;
      t->snap_at = race_track_at(t, t->n);
    } else if ((t->n - t->snap_n) >= span_frames) {
      uint32_t at = race_track_at(t, t->n);
      uint32_t frames = t->n - t->snap_n;
      uint32_t span = at - t->snap_at;
      uint32_t meas = ((span / frames) << 8U) + (((span % frames) << 8U) / frames);
      uint32_t ppm_q8 = (period_us << 8U) / 1000000U;  // about 1 ppm, 1/256 us
      uint32_t nominal = period_us << 8U;
      if ((meas > (nominal - (RACE_PER_PPM_MAX * ppm_q8))) && (meas < (nominal + (RACE_PER_PPM_MAX * ppm_q8)))) {
        bool up = meas > t->per_q8;
        uint32_t diff = up ? (meas - t->per_q8) : (t->per_q8 - meas);
        bool first = t->learned < 2U;
        if (first || (diff <= (RACE_PER_CLOSE_PPM * ppm_q8)) || ((t->rejects + 1U) >= RACE_PER_REJECTS)) {
          uint32_t step = first ? diff : (diff / 4U);
          if ((t->rejects + 1U) >= RACE_PER_REJECTS) {
            step = diff / 2U;
          }
          t->per_q8 = up ? (t->per_q8 + step) : (t->per_q8 - step);
          t->learned = MIN(t->learned + 1U, 0xFFU);
          t->rejects = 0U;
        } else if ((t->rejects == 0U) || (up == t->reject_up)) {
          t->rejects += 1U;
          t->reject_up = up;
        } else {
          t->rejects = 1U;
          t->reject_up = up;
        }
      }
      t->snap_n = t->n;
      t->snap_at = at;
    } else {
      // keep counting
    }
  }
}

// How far an unheld frame starts from its predicted earliest start. The prediction is the earliest of
// the last unheld starts, and through a run of holds those are old: if another sender's frame sat ahead
// of this one for all of them the prediction is that frame late, and the frame then starts into a hold
// that has not begun (owner's car, drive 000001f9: starts within 70 us of the hold's). So whoever
// plans from the prediction allows for what the bus has been seen to do: the latest a frame started
// after it, which is how late the prediction can be, and the earliest one started ahead of it. Both
// wear off slowly.
#define RACE_SPREAD_MAX_US 1000   // further off than this was not the bus's doing
#define RACE_SPREAD_KEEP 512U     // frames (10 s at 50 Hz) before either loses a quarter
static void race_track_spread_learn(RaceTrack *t, uint32_t start) {
  if (t->count >= 4U) {
    int32_t off = race_diff(start, race_track_at(t, t->n) - race_track_slack(t));
    if ((off < 0) && (off >= -RACE_SPREAD_MAX_US)) {
      t->early = MAX(t->early, (uint32_t)(-off));
    } else if ((off > 0) && (off <= RACE_SPREAD_MAX_US)) {
      t->late = MAX(t->late, (uint32_t)off);
    } else {
      // on time, or not the bus's doing
    }
  }
  t->spread_age += 1U;
  if (t->spread_age >= RACE_SPREAD_KEEP) {
    t->spread_age = 0U;
    t->early -= t->early / 4U;
    t->late -= t->late / 4U;
  }
}

static uint32_t race_track_spread(const RaceTrack *t) {
  return MAX(t->early, t->late);
}

// start: the frame's start on the bus; ok: it was not held back by our own hold
static void race_track_update(RaceTrack *t, uint32_t start, bool ok, uint32_t period_us) {
  uint32_t k = 0U;
  if (t->seen > 0U) {
    k = ((start - t->last) + (period_us / 2U)) / period_us;
  }
  if ((t->seen == 0U) || (k == 0U) || (k > 4U)) {
    t->n = 0U;
    t->head = 0U;
    t->count = 0U;
    t->seen = 0U;
    t->snap = false;
    if (t->per_q8 == 0U) {
      t->per_q8 = period_us << 8U;
    }
  } else {
    t->n += k;
  }
  t->last = start;
  if (ok) {
    race_track_spread_learn(t, start);
    t->start[t->head] = start;
    t->index[t->head] = t->n;
    t->head = (t->head + 1U) % RACE_TRACK_N;
    t->count = MIN(t->count + 1U, RACE_TRACK_N);
  }
  if (t->seen < 0xFFFFU) {
    t->seen += 1U;
  }
  race_track_learn(t, period_us);
}

static RaceTrack race_sender;
static RaceTrack race_beacon;

#endif  // BOARD_DRIVERS_RACE_TIMING_H
