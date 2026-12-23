/* tbd.c — 048 T022 event-seeded dual-code Beam-TBD (replaces legacy trail.c & acquire.c).
 *
 * Strictly integer C11 (R2), zero heap allocation after init (R6), deterministic (R3).
 * Uses local-SNR-ranked sparse EventRing endpoints + event-paired velocity hypotheses +
 * gated CDMA Successive Interference Cancellation (SIC) + GlobalClock phase exploitation.
 */
#include "tbd.h"
#include <string.h>

void tbd_init(TbdRing *r)
{
    memset(r, 0, sizeof *r);
}

void tbd_push(TbdRing *r, const uint8_t frame_m2[EVENT_W * EVENT_H], uint64_t t_us)
{
    uint16_t idx = r->head;
    r->t_us[idx] = t_us;
    memcpy(r->frames[idx], frame_m2, (size_t)EVENT_W * EVENT_H);
    r->head = (uint16_t)((r->head + 1u) % TBD_RING_FRAMES);
    if (r->count < TBD_RING_FRAMES) r->count++;
}

/* Integer floor(sqrt(x)) for 64-bit unsigned (zero float, R2). */
static uint64_t isqrt64(uint64_t x)
{
    uint64_t r = 0ull;
    uint64_t bit = 1ull << 62;
    while (bit > x) bit >>= 2;
    while (bit != 0ull) {
        if (x >= r + bit) {
            x -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    return r;
}

/* Evaluate one trail hypothesis on the 320x200 dense ring: 3x3 spatial sum along
 * pos(t) = (x_px, y_px) + v * (t - now), binned into 31 chip bins and scored with
 * exact integer L2 Pearson correlation + gated CDMA SIC.
 * L2 normalization crushes sparse foliage/glint kurtosis spikes (which inflate L1 q)
 * while keeping genuine 31-chip Gold beacons at q_l2 = 0.85..0.99 even at 100 m. */
static int eval_trail(const TbdRing *r, const int8_t tmpl_want[CORR_N],
                      const int8_t tmpl_other[CORR_N],
                      uint64_t epoch_us, uint32_t chip_hz_q8, uint64_t now_us,
                      uint8_t known_phase,
                      int32_t x_px_q8, int32_t y_px_q8, int32_t vx_q8, int32_t vy_q8,
                      uint16_t *q_out, uint8_t *phase_out, int64_t *energy_out)
{
    int32_t bins[CORR_N];
    uint8_t cnts[CORR_N];
    int64_t dev[CORR_N];
    int64_t total = 0, mean_q8 = 0, energy_l1 = 0;
    uint16_t i, k;
    uint16_t present = 0u;
    uint8_t ph_start, ph_end, ph;
    uint16_t best_q = 0u;
    uint8_t best_ph = 0u;
    int64_t best_en = 0;

    memset(bins, 0, sizeof bins);
    memset(cnts, 0, sizeof cnts);

    for (i = 0; i < r->count; i++) {
        uint64_t ft = r->t_us[i];
        int64_t dt_us = (int64_t)ft - (int64_t)now_us; /* <= 0 */
        int32_t px = (int32_t)((x_px_q8 + ((int64_t)vx_q8 * dt_us) / 1000000) >> 8);
        int32_t py = (int32_t)((y_px_q8 + ((int64_t)vy_q8 * dt_us) / 1000000) >> 8);
        int64_t chip;
        uint16_t b;
        int32_t sum;
        const uint8_t *f = r->frames[i];
        if (px < 1 || px >= (int32_t)EVENT_W - 1 || py < 1 || py >= (int32_t)EVENT_H - 1)
            continue;
        {
            const uint8_t *r0 = f + (size_t)(py - 1) * EVENT_W + (size_t)(px - 1);
            const uint8_t *r1 = r0 + EVENT_W;
            const uint8_t *r2 = r1 + EVENT_W;
            sum = (int32_t)r0[0] + r0[1] + r0[2]
                + (int32_t)r1[0] + r1[1] + r1[2]
                + (int32_t)r2[0] + r2[1] + r2[2];
        }
        chip = corr_chip_at(ft, epoch_us, chip_hz_q8);
        b = (uint16_t)(((uint64_t)chip) % CORR_N);
        bins[b] += sum;
        if (cnts[b] < 255u) cnts[b]++;
    }

    for (k = 0; k < CORR_N; k++) {
        if (cnts[k]) {
            dev[k] = ((int64_t)bins[k] * 256) / (int64_t)cnts[k];
            total += dev[k];
            present++;
        } else {
            dev[k] = 0;
        }
    }
    if (present < 22u) return 0;

    mean_q8 = total / (int64_t)present;
    for (k = 0; k < CORR_N; k++) {
        if (cnts[k]) {
            dev[k] -= mean_q8;
            energy_l1 += dev[k] < 0 ? -dev[k] : dev[k];
        }
    }
    if (energy_l1 < 512) return 0;

    if (known_phase < CORR_N) {
        /* Search known_phase +/- 1 (3 phases) so +/-1 chip clock drift never blinds the receiver */
        ph_start = 0u;
        ph_end   = 3u;
    } else {
        ph_start = 0u;
        ph_end   = CORR_N;
    }

    for (ph = ph_start; ph < ph_end; ph++) {
        uint8_t cur_ph = (known_phase < CORR_N)
            ? (uint8_t)(((uint32_t)known_phase + (uint32_t)CORR_N + (uint32_t)ph - 1u) % (uint32_t)CORR_N)
            : ph;
        int64_t c_other = 0;
        int64_t c_want = 0;
        uint64_t sum_sq = 0ull;
        int64_t en_use = energy_l1;
        uint8_t ci = cur_ph;
        uint64_t denom;
        uint16_t q;

        if (tmpl_other) {
            ci = cur_ph;
            for (k = 0; k < CORR_N; k++) {
                if (cnts[k]) c_other += tmpl_other[ci] > 0 ? dev[k] : -dev[k];
                ci = (uint8_t)(ci + 1u == CORR_N ? 0u : ci + 1u);
            }
        }
        /* Gated CDMA SIC: project out positive orthogonal wingtip ONLY when it genuinely
         * contributes >= 25% of window L1 energy (preserves zero false alarms on clutter). */
        if (tmpl_other && c_other > 0 && (c_other * 4) >= energy_l1) {
            int64_t amp = c_other / (int64_t)present;
            int64_t en_clean = 0;
            ci = cur_ph;
            for (k = 0; k < CORR_N; k++) {
                if (cnts[k]) {
                    int64_t v = dev[k] - (tmpl_other[ci] > 0 ? amp : -amp);
                    int64_t av = v < 0 ? -v : v;
                    en_clean += av;
                    sum_sq += (uint64_t)(v * v);
                    c_want += tmpl_want[ci] > 0 ? v : -v;
                }
                ci = (uint8_t)(ci + 1u == CORR_N ? 0u : ci + 1u);
            }
            en_use = en_clean;
        } else {
            ci = cur_ph;
            for (k = 0; k < CORR_N; k++) {
                if (cnts[k]) {
                    int64_t v = dev[k];
                    sum_sq += (uint64_t)(v * v);
                    c_want += tmpl_want[ci] > 0 ? v : -v;
                }
                ci = (uint8_t)(ci + 1u == CORR_N ? 0u : ci + 1u);
            }
        }

        if (c_want <= 0 || sum_sq == 0ull) continue;
        denom = isqrt64(sum_sq) * isqrt64((uint64_t)present * 256ull);
        if (denom == 0ull) continue;
        /* c_want * 256 * 16 / (sqrt(sum_sq) * sqrt(present * 256)) = (c_want / sqrt(sum_sq * present)) * 256 */
        {
            uint64_t q64 = ((uint64_t)c_want * 4096ull) / denom;
            q = q64 > 256ull ? 256u : (uint16_t)q64;
        }
        if (q > best_q || (q == best_q && en_use > best_en)) {
            best_q  = q;
            best_ph = cur_ph;
            best_en = en_use;
        }
    }

    if (best_q == 0u) return 0;
    *q_out      = best_q;
    *phase_out  = best_ph;
    *energy_out = best_en;
    return 1;
}

typedef struct { uint16_t x, y, snr_q8; } EpCand;
typedef struct { int16_t vx, vy; } VelHyp;

int tbd_acquire_code(const TbdRing *r, const EventRing *er, const GlobalClock *clk,
                     const BcnConfig *cfg, uint8_t code_id, uint64_t now_us,
                     BeamHypothesis *out)
{
    EpCand eps[48];
    uint16_t n_ep = 0u;
    EpCand olds[48];
    uint16_t n_old = 0u;
    int8_t tmpl_want[CORR_N], tmpl_other[CORR_N];
    /* Use narrow +/-1 phase window ONLY when clock was observed within 2 s; in longer blind
     * holdover fall back to full 31-phase search so emitter drift never blinds reacquisition! */
    uint8_t known_phase = (clock_is_synced(clk) && now_us >= clk->last_sync_us &&
                           (now_us - clk->last_sync_us) <= 2000000ull)
                          ? clk->chip_phase : 0xFFu;
    uint16_t max_cands = cfg->tbd_max_cands;
    int32_t vmax = (int32_t)cfg->tbd_vmax_px_s;
    int32_t vstep = (int32_t)(cfg->tbd_vstep_px_s ? cfg->tbd_vstep_px_s : 4u);
    uint16_t i, j, k;
    uint64_t dt_pair_us = 120000ull;
    BeamHypothesis best;
    int found = 0;

    if (r->count < 65u || er->count < 20u) return 0;
    if (max_cands > 48u) max_cands = 48u;

    corr_template(code_id == 0u ? cfg->code_a_bits : cfg->code_b_bits, tmpl_want);
    corr_template(code_id == 0u ? cfg->code_b_bits : cfg->code_a_bits, tmpl_other);

    /* 1. Gather top SNR-ranked unique endpoints from last 8 frames of EventRing */
    for (i = 0; i < 8u && i < er->count; i++) {
        uint16_t slot = (uint16_t)((er->head + EVENT_RING_FRAMES - 1u - i) % EVENT_RING_FRAMES);
        for (j = 0; j < er->n_events[slot]; j++) {
            const DiffEvent *ev = &er->events[slot][j];
            int dup = 0;
            for (k = 0; k < n_ep; k++) {
                int dx = (int)ev->x - (int)eps[k].x;
                int dy = (int)ev->y - (int)eps[k].y;
                if (dx < 0) dx = -dx;
                if (dy < 0) dy = -dy;
                if (dx <= 2 && dy <= 2) {
                    if (ev->snr_q8 > eps[k].snr_q8) {
                        eps[k].x = ev->x; eps[k].y = ev->y; eps[k].snr_q8 = ev->snr_q8;
                    }
                    dup = 1;
                    break;
                }
            }
            if (!dup) {
                if (n_ep < max_cands) {
                    eps[n_ep].x = ev->x; eps[n_ep].y = ev->y; eps[n_ep].snr_q8 = ev->snr_q8;
                    n_ep++;
                } else {
                    /* Replace lowest-SNR entry if stronger */
                    uint16_t worst = 0u;
                    for (k = 1u; k < n_ep; k++) if (eps[k].snr_q8 < eps[worst].snr_q8) worst = k;
                    if (ev->snr_q8 > eps[worst].snr_q8) {
                        eps[worst].x = ev->x; eps[worst].y = ev->y; eps[worst].snr_q8 = ev->snr_q8;
                    }
                }
            }
        }
    }
    if (n_ep == 0u) return 0;

    /* 2. Gather SNR-ranked older events (~third-word back) for velocity pairing */
    {
        uint16_t mid_back = (uint16_t)(r->count / 3u);
        uint16_t mid_slot = (uint16_t)((er->head + EVENT_RING_FRAMES - 1u - mid_back) % EVENT_RING_FRAMES);
        if (now_us > er->t_us[mid_slot]) dt_pair_us = now_us - er->t_us[mid_slot];
        if (dt_pair_us < 40000ull) dt_pair_us = 40000ull;

        for (i = 0; i < 10u && (mid_back + i) < er->count; i++) {
            uint16_t slot = (uint16_t)((er->head + EVENT_RING_FRAMES - 1u - (mid_back - 4u + i)) % EVENT_RING_FRAMES);
            for (j = 0; j < er->n_events[slot] && j < 24u; j++) {
                const DiffEvent *ev = &er->events[slot][j];
                int dup = 0;
                for (k = 0; k < n_old; k++) {
                    int dx = (int)ev->x - (int)olds[k].x;
                    int dy = (int)ev->y - (int)olds[k].y;
                    if (dx < 0) dx = -dx;
                    if (dy < 0) dy = -dy;
                    if (dx <= 2 && dy <= 2) { dup = 1; break; }
                }
                if (!dup && n_old < 48u) {
                    olds[n_old].x = ev->x; olds[n_old].y = ev->y; olds[n_old].snr_q8 = ev->snr_q8;
                    n_old++;
                }
            }
        }
    }

    memset(&best, 0, sizeof best);

    /* 3. Score static + event-paired velocity hypotheses per endpoint */
    for (i = 0; i < n_ep; i++) {
        VelHyp hyps[24];
        uint8_t n_h = 0u;
        hyps[n_h].vx = 0; hyps[n_h].vy = 0; n_h++;

        for (j = 0; j < n_old && n_h < 22u; j++) {
            int64_t dvx = ((int64_t)((int)eps[i].x - (int)olds[j].x) * 1000000) / (int64_t)dt_pair_us;
            int64_t dvy = ((int64_t)((int)eps[i].y - (int)olds[j].y) * 1000000) / (int64_t)dt_pair_us;
            int32_t qvx, qvy;
            int dup = 0;
            if (dvx < -vmax || dvx > vmax || dvy < -vmax || dvy > vmax) continue;
            /* Round to nearest vstep grid to dedupe without truncating toward zero */
            qvx = (int32_t)(((dvx + (dvx >= 0 ? vstep / 2 : -vstep / 2)) / vstep) * vstep);
            qvy = (int32_t)(((dvy + (dvy >= 0 ? vstep / 2 : -vstep / 2)) / vstep) * vstep);
            for (k = 0; k < n_h; k++) {
                if (hyps[k].vx == qvx && hyps[k].vy == qvy) { dup = 1; break; }
            }
            if (!dup) {
                hyps[n_h].vx = (int16_t)qvx;
                hyps[n_h].vy = (int16_t)qvy;
                n_h++;
            }
        }

        for (k = 0; k < n_h; k++) {
            uint16_t q = 0u;
            uint8_t ph = 0u;
            int64_t en = 0;
            if (!eval_trail(r, tmpl_want, tmpl_other, clk->epoch_us, clk->chip_hz_q8, now_us,
                            known_phase,
                            (int32_t)eps[i].x << 8, (int32_t)eps[i].y << 8,
                            (int32_t)hyps[k].vx << 8, (int32_t)hyps[k].vy << 8,
                            &q, &ph, &en))
                continue;
            if (en < (int64_t)cfg->tbd_min_trail_energy * 256) continue;
            if (!found || q > best.q_q8 || (q == best.q_q8 && en > best.energy)) {
                best.code_id = code_id;
                best.x_q8    = ((int32_t)eps[i].x - (int32_t)(EVENT_W / 2u)) << 8;
                best.y_q8    = ((int32_t)eps[i].y - (int32_t)(EVENT_H / 2u)) << 8;
                best.vx_q8   = (int32_t)hyps[k].vx << 8;
                best.vy_q8   = (int32_t)hyps[k].vy << 8;
                best.phase   = ph;
                best.q_q8    = q;
                best.energy  = en;
                found = 1;
            }
        }
    }

    /* Higher L2 bar on cold 31-phase search (0.78) vs GlobalClock-synced search (0.72) */
    {
        uint16_t min_q = (known_phase < CORR_N) ? 184u : 200u;
        if (cfg->q_lock_q8 > min_q) min_q = cfg->q_lock_q8;
        if (!found || best.q_q8 < min_q) return 0;
    }
    *out = best;
    return 1;
}

int tbd_recover_track(const TbdRing *r, const EventRing *er, const GlobalClock *clk,
                      const BcnConfig *cfg, uint8_t code_id,
                      int32_t xp_q8, int32_t yp_q8, int32_t vx_q8, int32_t vy_q8,
                      uint64_t now_us, BeamHypothesis *out)
{
    int8_t tmpl_want[CORR_N], tmpl_other[CORR_N];
    /* Use narrow +/-1 phase window ONLY when clock was observed within 2 s; in longer blind
     * holdover fall back to full 31-phase search so emitter drift never blinds reacquisition! */
    uint8_t known_phase = (clock_is_synced(clk) && now_us >= clk->last_sync_us &&
                           (now_us - clk->last_sync_us) <= 2000000ull)
                          ? clk->chip_phase : 0xFFu;
    int32_t pred_x_px = (xp_q8 >> 8) + (int32_t)(EVENT_W / 2u);
    int32_t pred_y_px = (yp_q8 >> 8) + (int32_t)(EVENT_H / 2u);
    int32_t cand_x[12], cand_y[12];
    uint8_t n_cand = 0u;
    int32_t vmax = (int32_t)cfg->tbd_vmax_px_s;
    int32_t step = (int32_t)(cfg->tbd_vstep_px_s >= 6u ? cfg->tbd_vstep_px_s : 6u);
    uint16_t i, j;
    uint8_t c;
    BeamHypothesis best;
    int found = 0;

    if (r->count < 65u) return 0;
    corr_template(code_id == 0u ? cfg->code_a_bits : cfg->code_b_bits, tmpl_want);
    corr_template(code_id == 0u ? cfg->code_b_bits : cfg->code_a_bits, tmpl_other);

    /* Always test predicted NOW-position (+ 4 tight ±2px neighbors) plus nearby SNR-ranked events */
    cand_x[n_cand] = pred_x_px;     cand_y[n_cand] = pred_y_px;     n_cand++;
    cand_x[n_cand] = pred_x_px + 2; cand_y[n_cand] = pred_y_px;     n_cand++;
    cand_x[n_cand] = pred_x_px - 2; cand_y[n_cand] = pred_y_px;     n_cand++;
    cand_x[n_cand] = pred_x_px;     cand_y[n_cand] = pred_y_px + 2; n_cand++;
    cand_x[n_cand] = pred_x_px;     cand_y[n_cand] = pred_y_px - 2; n_cand++;
    for (i = 0; i < 6u && i < er->count && n_cand < 12u; i++) {
        uint16_t slot = (uint16_t)((er->head + EVENT_RING_FRAMES - 1u - i) % EVENT_RING_FRAMES);
        for (j = 0; j < er->n_events[slot] && n_cand < 12u; j++) {
            const DiffEvent *ev = &er->events[slot][j];
            int32_t dx = (int32_t)ev->x - pred_x_px;
            int32_t dy = (int32_t)ev->y - pred_y_px;
            if (dx < -24 || dx > 24 || dy < -24 || dy > 24) continue;
            cand_x[n_cand] = (int32_t)ev->x;
            cand_y[n_cand] = (int32_t)ev->y;
            n_cand++;
        }
    }

    memset(&best, 0, sizeof best);
    for (c = 0; c < n_cand; c++) {
        int32_t v0x = vx_q8 >> 8;
        int32_t v0y = vy_q8 >> 8;
        int32_t dvx, dvy;
        /* Check turnaround/reversal seeds (0,0) and (-v0x, -v0y) first so sharp pendulum/turn
         * reversals never exceed the +/-36 px/s local velocity cone. */
        int32_t extra_v[2][2] = { { 0, 0 }, { -v0x, -v0y } };
        int ei;
        for (ei = 0; ei < 2; ei++) {
            int32_t vx = extra_v[ei][0], vy = extra_v[ei][1];
            uint16_t q = 0u;
            uint8_t ph = 0u;
            int64_t en = 0;
            if (vx < -vmax || vx > vmax || vy < -vmax || vy > vmax) continue;
            if (!eval_trail(r, tmpl_want, tmpl_other, clk->epoch_us, clk->chip_hz_q8, now_us,
                            known_phase, cand_x[c] << 8, cand_y[c] << 8, vx << 8, vy << 8,
                            &q, &ph, &en))
                continue;
            if (en < (int64_t)cfg->tbd_min_trail_energy * 256) continue;
            if (!found || q > best.q_q8) {
                best.code_id = code_id;
                best.x_q8    = (cand_x[c] - (int32_t)(EVENT_W / 2u)) << 8;
                best.y_q8    = (cand_y[c] - (int32_t)(EVENT_H / 2u)) << 8;
                best.vx_q8   = vx << 8;
                best.vy_q8   = vy << 8;
                best.phase   = ph;
                best.q_q8    = q;
                best.energy  = en;
                found = 1;
            }
        }
        /* Local velocity refinement cone around prior velocity (+/- 36 px/s) */
        for (dvy = -36; dvy <= 36; dvy += step) {
            int32_t vy = v0y + dvy;
            if (vy < -vmax || vy > vmax) continue;
            for (dvx = -36; dvx <= 36; dvx += step) {
                int32_t vx = v0x + dvx;
                uint16_t q = 0u;
                uint8_t ph = 0u;
                int64_t en = 0;
                if (vx < -vmax || vx > vmax) continue;
                if (!eval_trail(r, tmpl_want, tmpl_other, clk->epoch_us, clk->chip_hz_q8, now_us,
                                known_phase,
                                cand_x[c] << 8, cand_y[c] << 8,
                                vx << 8, vy << 8,
                                &q, &ph, &en))
                    continue;
                if (en < (int64_t)cfg->tbd_min_trail_energy * 256) continue;
                if (!found || q > best.q_q8) {
                    best.code_id = code_id;
                    best.x_q8    = (cand_x[c] - (int32_t)(EVENT_W / 2u)) << 8;
                    best.y_q8    = (cand_y[c] - (int32_t)(EVENT_H / 2u)) << 8;
                    best.vx_q8   = vx << 8;
                    best.vy_q8   = vy << 8;
                    best.phase   = ph;
                    best.q_q8    = q;
                    best.energy  = en;
                    found = 1;
                }
            }
        }
    }
    if (!found || best.q_q8 < 179u) return 0;
    *out = best;
    return 1;
}
