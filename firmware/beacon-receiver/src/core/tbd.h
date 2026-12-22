/* tbd.h — 048 T022 event-seeded dual-code Beam-TBD (replaces legacy trail.c & acquire.c).
 *
 * Implements FR-004 (always-on dual-code acquisition), FR-005 (event-seeded nomination),
 * FR-006 (GlobalClock phase exploitation), and FR-007 (high-slew multi-candidate narrowing)
 * with CDMA Successive Interference Cancellation (SIC) so overlapping Code A + Code B wingtips
 * at 25-100 m both decode cleanly with zero ID swaps.
 */
#ifndef BEACON_TBD_H
#define BEACON_TBD_H

#include "clock.h"
#include "config.h"
#include "corr.h"
#include "event_diff.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TBD_RING_FRAMES 80u

typedef struct {
    uint8_t  code_id;       /* 0 = Code A (PORT), 1 = Code B (STARBOARD)                             */
    int32_t  x_q8, y_q8;    /* Endpoint position on M2 320x200 centre-origin grid (q8 px)            */
    int32_t  vx_q8, vy_q8;  /* Velocity hypothesis (M2 px/s q8)                                      */
    uint8_t  phase;         /* Matched Gold-31 phase (GlobalClock.chip_phase if synced; else 0..30)  */
    uint16_t q_q8;          /* Normalized correlation quality |corr|*256 / energy (CDMA SIC cleaned) */
    int64_t  energy;        /* Along-trail temporal AC energy (flat-noise guard)                     */
} BeamHypothesis;

typedef struct {
    uint16_t head;
    uint16_t count;
    uint64_t t_us[TBD_RING_FRAMES];
    uint8_t  frames[TBD_RING_FRAMES][EVENT_W * EVENT_H];
} TbdRing;

void tbd_init(TbdRing *r);
void tbd_push(TbdRing *r, const uint8_t frame_m2[EVENT_W * EVENT_H], uint64_t t_us);

/* Cold or GlobalClock-synced event-seeded Beam-TBD acquisition for a single target `code_id`.
 * Uses sparse events in `er` to nominate SNR-ranked endpoints and event-paired velocity hypotheses,
 * then scores them along `r` using CDMA SIC against the orthogonal code.
 * Returns 1 and fills `out` if a hypothesis clears `cfg->q_lock_q8` & `cfg->tbd_min_trail_energy`. */
int tbd_acquire_code(const TbdRing *r, const EventRing *er, const GlobalClock *clk,
                     const BcnConfig *cfg, uint8_t code_id, uint64_t now_us,
                     BeamHypothesis *out);

/* Local high-slew recovery for an existing PRECISION track whose aperture missed a tick (replaces
 * legacy trail_search cleanly for pend4 & high-slew recovery). Searches around predicted (xp, yp)
 * and velocity (vx, vy), using GlobalClock phase when synced. Returns 1 if `out->q_q8 >= q_fix`. */
int tbd_recover_track(const TbdRing *r, const EventRing *er, const GlobalClock *clk,
                      const BcnConfig *cfg, uint8_t code_id,
                      int32_t xp_q8, int32_t yp_q8, int32_t vx_q8, int32_t vy_q8,
                      uint64_t now_us, BeamHypothesis *out);

#ifdef __cplusplus
}
#endif
#endif /* BEACON_TBD_H */
