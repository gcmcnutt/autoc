/* clock.h — 048 T020 promoted receiver-global clock & phase state machine (FR-006, data-model.md §1).
 *
 * Unifies T083 (windowed emitter chip-rate tracking) and T081 (receiver-global Gold-31 phase) so every
 * acquisition search, warm re-entry, and track slot shares ONE clock and ONE phase holdover state.
 * Integer-only C11, zero external dependencies, no heap allocation.
 */
#ifndef BEACON_CLOCK_H
#define BEACON_CLOCK_H

#include "config.h"
#include "corr.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CLK_UNSYNCED     0u
#define CLK_PHASE_LOCKED 1u
#define CLK_RATE_LOCKED  2u

typedef struct {
    uint8_t  state;             /* CLK_UNSYNCED | CLK_PHASE_LOCKED | CLK_RATE_LOCKED                 */
    uint64_t epoch_us;          /* Reference monotonic sensor timestamp (us)                         */
    uint32_t chip_hz_q8;        /* Estimated emitter chip rate (Hz * 256; nominal 120.75 * 256)      */
    uint8_t  chip_phase;        /* Global absolute Gold-31 chip phase 0..30 (0xFF = unknown)         */
    uint64_t last_sync_us;      /* Timestamp of last confirmed high-q phase witness (us)             */
    uint64_t holdover_max_us;   /* Max blind holdover before reverting to CLK_UNSYNCED               */
    int32_t  rate_acc_chips;    /* Accumulated wrapped phase steps in current T083 window            */
    uint16_t rate_obs;          /* Valid witness ticks in current T083 window                        */

    /* internal T083 window bookkeeping */
    uint64_t rate_t0_us;
    uint8_t  rate_prev_phase;
    uint8_t  rate_prev_valid;
    uint32_t rate_corrections;
    uint8_t  disagree_streak;
} GlobalClock;

void clock_init(GlobalClock *c, const BcnConfig *cfg, uint64_t epoch_us);

/* Expire CLK_PHASE_LOCKED / CLK_RATE_LOCKED -> CLK_UNSYNCED when blind > holdover_max_us. */
void clock_tick_holdover(GlobalClock *c, uint64_t now_us);

/* Observe a confirmed high-q track's absolute phase. Updates state, chip_phase, last_sync_us,
 * and runs the T083 5 s windowed rate estimator. Returns 1 if chip_hz_q8 was retuned (caller
 * should retune all active track slots), 0 otherwise. */
int clock_observe(GlobalClock *c, const BcnConfig *cfg, uint8_t witness_phase,
                  uint16_t witness_q_q8, uint64_t now_us);

static inline int clock_is_synced(const GlobalClock *c)
{
    return c->state != CLK_UNSYNCED && c->chip_phase < CORR_N;
}

#ifdef __cplusplus
}
#endif
#endif /* BEACON_CLOCK_H */
