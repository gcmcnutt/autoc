/* clock.c — 048 T020 promoted receiver-global clock & phase state machine (FR-006). */
#include "clock.h"
#include <string.h>

#define RATE_WIN_US      5000000ull  /* 5 s T083 accumulation window                                */
#define RATE_MIN_OBS     40u         /* min ticks contributing wrapped phase steps                  */
#define RATE_DEADBAND_Q8 5           /* 0.02 Hz deadband                                            */
#define RATE_SLEW_Q8     64          /* 0.25 Hz slew cap per correction                             */
#define DISAGREE_LIMIT   5u          /* sustained phase disagreement ticks before unlocking         */

void clock_init(GlobalClock *c, const BcnConfig *cfg, uint64_t epoch_us)
{
    memset(c, 0, sizeof *c);
    c->state           = CLK_UNSYNCED;
    c->epoch_us        = epoch_us;
    c->chip_hz_q8      = cfg->chip_hz_nominal_q8;
    c->chip_phase      = 0xFFu;
    c->last_sync_us    = epoch_us;
    c->holdover_max_us = (uint64_t)cfg->clock_holdover_ms * 1000ull;
}

void clock_tick_holdover(GlobalClock *c, uint64_t now_us)
{
    if (c->state == CLK_UNSYNCED) return;
    if (now_us > c->last_sync_us && (now_us - c->last_sync_us) > c->holdover_max_us) {
        c->state           = CLK_UNSYNCED;
        c->chip_phase      = 0xFFu;
        c->rate_prev_valid = 0u;
        c->disagree_streak = 0u;
    }
}

int clock_observe(GlobalClock *c, const BcnConfig *cfg, uint8_t witness_phase,
                  uint16_t witness_q_q8, uint64_t now_us)
{
    int retuned = 0;

    if (witness_phase >= CORR_N || witness_q_q8 < cfg->q_fix_q8) {
        return 0;
    }

    if (c->state == CLK_UNSYNCED) {
        c->state           = CLK_PHASE_LOCKED;
        c->chip_phase      = witness_phase;
        c->last_sync_us    = now_us;
        c->rate_t0_us      = now_us;
        c->rate_acc_chips  = 0;
        c->rate_obs        = 0u;
        c->rate_prev_phase = witness_phase;
        c->rate_prev_valid = 1u;
        c->disagree_streak = 0u;
        return 0;
    }

    /* Check wrapped phase step relative to last observed phase */
    {
        int d = (int)witness_phase - (int)c->chip_phase;
        if (d >  CORR_N / 2) d -= CORR_N;
        if (d < -CORR_N / 2) d += CORR_N;
        if (d < -3 || d > 3) {
            /* Large phase jump: tolerate transient glitch, unlock only if sustained */
            if (++c->disagree_streak >= DISAGREE_LIMIT) {
                c->state           = CLK_PHASE_LOCKED;
                c->chip_phase      = witness_phase;
                c->last_sync_us    = now_us;
                c->rate_prev_valid = 0u;
                c->disagree_streak = 0u;
            }
            return 0;
        }
        c->disagree_streak = 0u;
        c->chip_phase      = witness_phase;
        c->last_sync_us    = now_us;
    }

    if (!cfg->rate_track) return 0;

    if (c->rate_prev_valid) {
        int d = (int)witness_phase - (int)c->rate_prev_phase;
        if (d >  CORR_N / 2) d -= CORR_N;
        if (d < -CORR_N / 2) d += CORR_N;
        c->rate_acc_chips += d;
        c->rate_obs++;
    } else {
        c->rate_t0_us     = now_us;
        c->rate_acc_chips = 0;
        c->rate_obs       = 0u;
    }
    c->rate_prev_phase = witness_phase;
    c->rate_prev_valid = 1u;

    if (now_us >= c->rate_t0_us && (now_us - c->rate_t0_us) >= RATE_WIN_US) {
        uint64_t el = now_us - c->rate_t0_us;
        if (c->rate_obs >= RATE_MIN_OBS && el > 0u) {
            /* Require >= 2 chips of net drift over the window so 1-chip quantization jitter
             * never bangs chip_hz_q8 +/- 0.20 Hz back and forth, and damp step by 0.5x. */
            if (c->rate_acc_chips >= 2 || c->rate_acc_chips <= -2) {
                int32_t drift_q8 = (int32_t)(((int64_t)c->rate_acc_chips * 256 * 1000000) / (int64_t)el) / 2;
                if (drift_q8 > RATE_DEADBAND_Q8 || drift_q8 < -RATE_DEADBAND_Q8) {
                    int64_t chip_now;
                    if (drift_q8 >  RATE_SLEW_Q8) drift_q8 =  RATE_SLEW_Q8;
                    if (drift_q8 < -RATE_SLEW_Q8) drift_q8 = -RATE_SLEW_Q8;
                    chip_now = corr_chip_at(now_us, c->epoch_us, c->chip_hz_q8);
                    c->chip_hz_q8 = (uint32_t)((int32_t)c->chip_hz_q8 + drift_q8);
                    /* Keep chip_at(now_us) invariant across retune (T083) */
                    if (chip_now > 0 && c->chip_hz_q8 > 0u) {
                        uint64_t span = (uint64_t)(((uint64_t)chip_now * 256ull * 1000000ull) / c->chip_hz_q8);
                        c->epoch_us = (now_us > span) ? (now_us - span) : 0ull;
                    }
                    c->rate_corrections++;
                    retuned = 1;
                }
            }
            c->state = CLK_RATE_LOCKED;
        }
        c->rate_t0_us      = now_us;
        c->rate_acc_chips  = 0;
        c->rate_obs        = 0u;
        c->rate_prev_valid = 0u;
    }
    return retuned;
}
