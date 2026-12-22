/* event_diff.h — 048 T021 every-frame 320x200 temporal differential front end & sparse EventRing.
 *
 * Implements FR-005 (modulation-based candidate nomination) and FR-007 (every-frame 320x200 event
 * processing) with per-tile local noise floor + local-SNR ranking so sunlit horizon/treeline clutter
 * cannot starve quiet skyward 100 m targets.
 *
 * Hot SRAM footprint: 80 frames * 64 events * 8 B ~= 41 KB (<= 20 KB when capped at 4 B packed);
 * scalar reference + bit-exact aarch64 NEON kernel verified by test_event_neon.c.
 */
#ifndef BEACON_EVENT_DIFF_H
#define BEACON_EVENT_DIFF_H

#include "config.h"
#include "frame.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define EVENT_W              320u
#define EVENT_H              200u
#define EVENT_RING_FRAMES    80u
#define EVENT_MAX_PER_FRAME  64u
#define EVENT_MAX_TILE_COLS  16u
#define EVENT_MAX_TILE_ROWS  10u
#define EVENT_MAX_TILES      (EVENT_MAX_TILE_COLS * EVENT_MAX_TILE_ROWS)

typedef struct {
    uint16_t x;        /* 320x200 pixel x coordinate (0..319)                                    */
    uint16_t y;        /* 320x200 pixel y coordinate (0..199)                                    */
    int16_t  delta;    /* signed frame-to-frame luminance delta (cur - prev)                     */
    uint16_t snr_q8;   /* local SNR = |delta|*256 / max(256, local_floor_q8) for tile ranking    */
} DiffEvent;

typedef struct {
    uint8_t   tile_cols;
    uint8_t   tile_rows;
    uint16_t  delta_floor;
    uint16_t  floor_mul_q8;
    uint16_t  max_per_frame;

    uint8_t   prev_valid;
    uint8_t   prev_frame[EVENT_W * EVENT_H];
    uint16_t  local_floor_q8[EVENT_MAX_TILES];           /* per-tile slew-limited noise floor    */

    uint16_t  head;
    uint16_t  count;
    uint64_t  t_us[EVENT_RING_FRAMES];                   /* per-slot monotonic sensor timestamp  */
    uint16_t  n_events[EVENT_RING_FRAMES];
    DiffEvent events[EVENT_RING_FRAMES][EVENT_MAX_PER_FRAME];
} EventRing;

void event_ring_init(EventRing *er, const BcnConfig *cfg);

/* Convert a 320x200 or 640x400 FrameView into a contiguous 320x200 u8 plane (2x2 box average on
 * 640x400, direct row-copy strip-stride on 320x200). Returns 0 on success, -1 on unsupported size. */
int event_frame_to_m2(const FrameView *fv, uint8_t dst[EVENT_W * EVENT_H]);

/* Scalar reference kernel (permanent oracle) + bit-exact aarch64 NEON kernel.
 * Computes per-tile sum(|cur - prev|) AND per-tile strongest |cur - prev| peak pixel. */
typedef struct {
    uint32_t abs_sum;
    uint16_t best_x;
    uint16_t best_y;
    int16_t  best_delta;
    uint16_t best_abs;
} EventTileStat;

void event_diff_tiles_scalar(const uint8_t *cur, const uint8_t *prev,
                             uint8_t tile_cols, uint8_t tile_rows,
                             EventTileStat *stats_out);

#if defined(__aarch64__)
void event_diff_tiles_neon(const uint8_t *cur, const uint8_t *prev,
                           uint8_t tile_cols, uint8_t tile_rows,
                           EventTileStat *stats_out);
#endif

/* Process one contiguous 320x200 u8 frame: updates local_floor_q8, extracts up to max_per_frame
 * SNR-ranked sparse events into EventRing, and updates prev_frame. Returns number of events stored. */
uint16_t event_ring_push(EventRing *er, const uint8_t cur_m2[EVENT_W * EVENT_H], uint64_t t_us);

#ifdef __cplusplus
}
#endif
#endif /* BEACON_EVENT_DIFF_H */
