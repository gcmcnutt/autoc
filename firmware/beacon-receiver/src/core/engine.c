/* engine.c — 048 rethought receiver orchestration: frames in, 20 Hz records out.
 *
 * Clean-cut replaces legacy single-code acquire.c and raw-brightness trail.c (Constitution III) with:
 *   - GlobalClock  (clock.c): promoted T083 rate + T081 global phase + blind holdover
 *   - EventRing    (event_diff.c): every-frame 320x200 per-tile local-SNR differential front end
 *   - TbdRing      (tbd.c): always-on dual-code event-seeded Beam-TBD + gated CDMA SIC
 *
 * Determinism contract: identical FrameView sequences -> byte-identical record sequences (R3, R6).
 */
#include "engine.h"
#include "clock.h"
#include "event_diff.h"
#include "tbd.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TICK_US 50000u                 /* 20 Hz control tick, exact                                   */

struct Engine {
    BcnConfig   cfg;
    Bank        bank;
    Agc         agc;
    Sched       sched;
    GlobalClock clk;
    EventRing   events;
    TbdRing     tbd;
    EngineEmit  emit;
    void       *user;

    uint64_t t0_us;
    uint64_t frame_idx;
    uint64_t last_tick;
    uint32_t rec_seq;
    uint16_t frame_w, frame_h;
    uint8_t  roi_peak;
    int32_t  roi[TRK_MAX_EXTENT * TRK_MAX_EXTENT];
    uint8_t  m2_scratch[EVENT_W * EVENT_H];

    uint8_t  field_on;
    uint8_t  field_valid;
    uint8_t  field[BCN_FIELD_W * BCN_FIELD_H];
    uint8_t  preview_on;
    uint8_t  preview_valid;
    uint8_t  preview[BCN_PREVIEW_MAX_W * BCN_PREVIEW_MAX_H];
};

static void field_update(Engine *e, const FrameView *fv)
{
    uint16_t cy, cx;
    if (!fv->w || !fv->h) return;
    for (cy = 0; cy < BCN_FIELD_H; cy++) {
        uint32_t y0 = (uint32_t)cy * fv->h / BCN_FIELD_H;
        uint32_t y1 = (uint32_t)(cy + 1) * fv->h / BCN_FIELD_H;
        for (cx = 0; cx < BCN_FIELD_W; cx++) {
            uint32_t x0 = (uint32_t)cx * fv->w / BCN_FIELD_W;
            uint32_t x1 = (uint32_t)(cx + 1) * fv->w / BCN_FIELD_W;
            uint32_t sum = 0, n = 0, y, x;
            uint8_t mx = 0;
            int32_t c;
            for (y = y0; y < y1; y++) {
                const uint8_t *r = fv->data + (size_t)y * fv->stride;
                for (x = x0; x < x1; x++) {
                    if (r[x] > mx) mx = r[x];
                    sum += r[x];
                    n++;
                }
            }
            c = n ? (int32_t)mx - (int32_t)(sum / n) : 0;
            if (c < 0) c = 0;
            if (c > 255) c = 255;
            e->field[cy * BCN_FIELD_W + cx] = (uint8_t)c;
        }
    }
    e->field_valid = 1u;
}

void engine_field_enable(Engine *e, int on) { e->field_on = on ? 1u : 0u; }
const uint8_t *engine_field_map(const Engine *e)
{
    return (e->field_on && e->field_valid) ? e->field : NULL;
}

static void preview_update(Engine *e, const FrameView *fv)
{
    const unsigned d = (fv->w <= BCN_PREVIEW_MAX_W && fv->h <= BCN_PREVIEW_MAX_H) ? 1u : BCN_PREVIEW_DIV;
    unsigned pw = fv->w / d, ph = fv->h / d, py, px;
    if (!pw || !ph || pw > BCN_PREVIEW_MAX_W || ph > BCN_PREVIEW_MAX_H) return;
    for (py = 0; py < ph; py++) {
        if (d == 1u) {
            memcpy(e->preview + (size_t)py * pw, fv->data + (size_t)py * fv->stride, pw);
        } else {
            const uint8_t *r0 = fv->data + (size_t)(py * d) * fv->stride;
            const uint8_t *r1 = r0 + fv->stride;
            uint8_t *o = e->preview + (size_t)py * pw;
            for (px = 0; px < pw; px++) {
                unsigned sx = px * d;
                uint8_t a = r0[sx], b = r0[sx + 1], c = r1[sx], g = r1[sx + 1];
                uint8_t m = a > b ? a : b;
                uint8_t n = c > g ? c : g;
                o[px] = m > n ? m : n;
            }
        }
    }
    e->preview_valid = 1u;
}

int engine_preview_enable(Engine *e, int on)
{
    unsigned d = (e->frame_w <= BCN_PREVIEW_MAX_W && e->frame_h <= BCN_PREVIEW_MAX_H) ? 1u : BCN_PREVIEW_DIV;
    if (on && ((unsigned)e->frame_w / d > BCN_PREVIEW_MAX_W ||
               (unsigned)e->frame_h / d > BCN_PREVIEW_MAX_H))
        return -1;
    e->preview_on = on ? 1u : 0u;
    return 0;
}

const uint8_t *engine_preview_map(const Engine *e, unsigned *w, unsigned *h)
{
    unsigned d;
    if (!e->preview_on || !e->preview_valid) return NULL;
    d = (e->frame_w <= BCN_PREVIEW_MAX_W && e->frame_h <= BCN_PREVIEW_MAX_H) ? 1u : BCN_PREVIEW_DIV;
    if (w) *w = (unsigned)e->frame_w / d;
    if (h) *h = (unsigned)e->frame_h / d;
    return e->preview;
}

int engine_open(Engine **out, const BcnConfig *cfg, EngineEmit emit, void *user,
                char *err, size_t err_len)
{
    Engine *e;
    unsigned w, h;
    if (cfg->n_chips != CORR_N) {
        snprintf(err, err_len, "engine: [code] n_chips = %u but the correlator is Gold-%d",
                 (unsigned)cfg->n_chips, CORR_N);
        return -1;
    }
    if (sscanf(cfg->camera_mode, "%ux%u", &w, &h) != 2) {
        snprintf(err, err_len, "engine: [camera] mode \"%s\" is not WxH", cfg->camera_mode);
        return -1;
    }
    e = calloc(1, sizeof *e);
    if (!e) { snprintf(err, err_len, "engine: out of memory"); return -1; }
    e->cfg = *cfg;
    e->emit = emit;
    e->user = user;
    e->frame_w = (uint16_t)w;
    e->frame_h = (uint16_t)h;
    bank_init(&e->bank, &e->cfg);
    agc_init(&e->agc, &e->cfg);
    clock_init(&e->clk, &e->cfg, 0ull);
    event_ring_init(&e->events, &e->cfg);
    tbd_init(&e->tbd);
    sched_init(&e->sched, &e->cfg, cfg->fps ? 1000000u / cfg->fps : 3617u);
    *out = e;
    return 0;
}

uint32_t engine_chip_hz_q8(const Engine *e) { return e->clk.chip_hz_q8; }
uint32_t engine_rate_corrections(const Engine *e) { return e->clk.rate_corrections; }

void engine_controls(const Engine *e, uint32_t *exposure_us, uint16_t *gain_q8)
{
    *exposure_us = e->agc.exposure_us;
    *gain_q8 = e->agc.gain_q8;
}
const Bank *engine_bank(const Engine *e) { return &e->bank; }

int engine_seed(Engine *e, uint8_t code_id, int32_t x_q8, int32_t y_q8, uint32_t chip_hz_q8)
{
    (void)chip_hz_q8;
    return bank_seed(&e->bank, &e->cfg, code_id, TRK_SCALE_MEDIUM, x_q8, y_q8,
                     e->clk.chip_hz_q8, e->clk.epoch_us, e->t0_us + e->frame_idx * 3472ull);
}

static void extract(const FrameView *fv, int16_t cx, int16_t cy,
                    uint8_t extent, uint8_t f, int32_t *roi, uint8_t *raw_peak)
{
    int64_t denom = ((int64_t)fv->exposure_us * fv->gain_q8) >> 8;
    int16_t half = (int16_t)(extent / 2u);
    int16_t px, py;
    uint8_t peak = *raw_peak;
    if (denom <= 0) denom = 1;

    for (py = 0; py < extent; py++) {
        for (px = 0; px < extent; px++) {
            int32_t nx0 = (int32_t)(cx - half + px) * f;
            int32_t ny0 = (int32_t)(cy - half + py) * f;
            int32_t sum = 0;
            int32_t dx, dy;
            if (nx0 >= 0 && ny0 >= 0 && nx0 + f <= fv->w && ny0 + f <= fv->h) {
                for (dy = 0; dy < f; dy++) {
                    const uint8_t *r = fv->data + (size_t)(ny0 + dy) * fv->stride + nx0;
                    for (dx = 0; dx < f; dx++) {
                        sum += r[dx];
                        if (r[dx] > peak) peak = r[dx];
                    }
                }
            }
            roi[py * extent + px] = (int32_t)(((int64_t)sum << 14) / denom);
        }
    }
    *raw_peak = peak;
}

/* Per-code clash check ONLY: Code A and Code B may occupy the exact same pixel (25-100 m CDMA). */
static int has_same_code_near(const Bank *b, uint8_t code_id, int32_t x_q8, int32_t y_q8)
{
    int i;
    for (i = 0; i < b->max_slots; i++) {
        const Track *t = &b->slots[i].trk;
        int32_t dx, dy;
        if (!b->slots[i].used || t->code_id != code_id) continue;
        dx = t->x_q8 - x_q8; if (dx < 0) dx = -dx;
        dy = t->y_q8 - y_q8; if (dy < 0) dy = -dy;
        if (dx < (8 << 8) && dy < (8 << 8)) return 1;
    }
    return 0;
}

static void tick(Engine *e, uint64_t tick_end_us)
{
    BcnRecord rec;
    int i;
    uint8_t cid;
    uint32_t dt_us = TICK_US;

    clock_tick_holdover(&e->clk, tick_end_us);

    for (i = 0; i < e->bank.max_slots; i++) {
        BankSlot *s = &e->bank.slots[i];
        Track *t = &s->trk;
        if (!s->used) continue;
        track_tick(t, &e->cfg, tick_end_us, dt_us);
        t->t_int_chips = agc_integration(&e->agc, &e->cfg, t->q_q8, t->t_int_chips);
        t->saturated = 0;
    }
    bank_tick(&e->bank, &e->cfg);

    /* 1. High-slew tracking & recovery via Beam-TBD for precision tracks that missed their static
     *    aperture fix OR are moving fast enough (>20 M2 px/s) to smear across a static 258 ms ROI.
     *    Pass NOW-position (xr_q8, yr_q8), NOT lagged xp_q8! */
    for (i = 0; i < e->bank.max_slots; i++) {
        BankSlot *s = &e->bank.slots[i];
        Track *t = &s->trk;
        BeamHypothesis hyp;
        int32_t spd_q8;
        if (!s->used || s->role != BANK_ROLE_PRECISION) continue;
        if (t->state != TRK_CONFIRMED && t->state != TRK_HOLD) continue;
        spd_q8 = (t->vx_q8 < 0 ? -t->vx_q8 : t->vx_q8) + (t->vy_q8 < 0 ? -t->vy_q8 : t->vy_q8);
        if (t->measured_fix && t->q_q8 >= e->cfg.q_fix_q8 && spd_q8 < (20 << 8)) continue;
        if (tbd_recover_track(&e->tbd, &e->events, &e->clk, &e->cfg, t->code_id,
                              t->xr_q8, t->yr_q8, t->vx_q8, t->vy_q8, tick_end_us, &hyp)) {
            track_apply_trail_fix(t, &e->cfg, hyp.x_q8, hyp.y_q8, hyp.vx_q8, hyp.vy_q8,
                                  hyp.q_q8, tick_end_us, dt_us);
            t->chip_phase = hyp.phase;
        }
    }

    /* 2. Always-on dual-code acquisition (FR-004): runs independently for EVERY enabled code in
     *    code_mask that currently has no CONFIRMED precision track (never gated on !have_confirmed). */
    for (cid = 0u; cid < 2u; cid++) {
        int have_conf = 0;
        BeamHypothesis hyp;
        if (!(e->cfg.code_mask & (1u << cid))) continue;
        for (i = 0; i < e->bank.max_slots; i++) {
            const BankSlot *s = &e->bank.slots[i];
            if (s->used && s->role == BANK_ROLE_PRECISION &&
                s->trk.code_id == cid && s->trk.state == TRK_CONFIRMED) {
                have_conf = 1;
                break;
            }
        }
        if (have_conf) continue;

        if (tbd_acquire_code(&e->tbd, &e->events, &e->clk, &e->cfg, cid, tick_end_us, &hyp)) {
            if (!has_same_code_near(&e->bank, cid, hyp.x_q8, hyp.y_q8)) {
                /* High-confidence full-word TBD match (>= q_fix) seeds at FINE (320x200) or MEDIUM
                 * (640x400) with velocity & phase already initialized so moving targets stay centered. */
                uint8_t init_scale = (e->frame_w <= EVENT_W) ? TRK_SCALE_FINE : TRK_SCALE_MEDIUM;
                int slot = bank_seed(&e->bank, &e->cfg, cid, init_scale,
                                     hyp.x_q8, hyp.y_q8, e->clk.chip_hz_q8,
                                     e->clk.epoch_us, tick_end_us);
                if (slot >= 0) {
                    Track *nt = &e->bank.slots[slot].trk;
                    nt->vx_q8 = hyp.vx_q8;
                    nt->vy_q8 = hyp.vy_q8;
                    nt->chip_phase = hyp.phase;
                    nt->q_q8 = hyp.q_q8;
                    if (hyp.q_q8 >= 205u && hyp.q_q8 >= e->cfg.q_fix_q8) {
                        /* High-confidence L2 Pearson full-word Beam-TBD match (>= 0.80): promote
                         * directly to PRECISION so moving targets emit immediately with <10^-6 FAR. */
                        nt->state = TRK_CONFIRMED;
                        nt->measured_fix = 1u;
                        nt->last_fix_us = tick_end_us;
                        e->bank.slots[slot].role = BANK_ROLE_PRECISION;
                        track_apply_trail_fix(nt, &e->cfg, hyp.x_q8, hyp.y_q8,
                                              hyp.vx_q8, hyp.vy_q8, hyp.q_q8, tick_end_us, dt_us);
                    }
                }
            }
        }
    }

    /* 3. GlobalClock observation (T083 rate + T081 phase) from the strongest confirmed track */
    {
        const Track *best = NULL;
        for (i = 0; i < e->bank.max_slots; i++) {
            const BankSlot *s = &e->bank.slots[i];
            if (!s->used || s->trk.state != TRK_CONFIRMED || s->trk.chip_phase >= CORR_N) continue;
            if (!best || s->trk.q_q8 > best->q_q8) best = &s->trk;
        }
        if (best && clock_observe(&e->clk, &e->cfg, best->chip_phase, best->q_q8, tick_end_us)) {
            for (i = 0; i < e->bank.max_slots; i++)
                if (e->bank.slots[i].used)
                    track_retune(&e->bank.slots[i].trk, e->clk.chip_hz_q8, tick_end_us);
        }
    }

    agc_exposure(&e->agc, &e->cfg, e->roi_peak);
    e->roi_peak = 0;

    bcn_record_init(&rec, e->cfg.build_id, e->cfg.config_hash);
    rec.t_us = tick_end_us;
    rec.seq = e->rec_seq++;
    rec.tick_index = (uint32_t)e->last_tick;
    rec.n_tracks = bank_emit(&e->bank, &e->cfg, &rec);
    rec.n_slots_used = bank_slots_used(&e->bank);
    rec.deadline_margin_us = 0;
    if (e->agc.settling_ticks) {
        uint8_t k;
        for (k = 0; k < rec.n_tracks; k++) rec.tracks[k].flags |= BCN_F_AGC_SETTLING;
    }
    e->emit(&rec, e->user);
}

void engine_frame(Engine *e, const FrameView *fv)
{
    int i;
    uint64_t tk;

    if (e->frame_idx == 0) {
        e->t0_us = fv->t_us;
        clock_init(&e->clk, &e->cfg, fv->t_us);
    }
    e->frame_idx++;

    /* 1. Per-slot precision aperture extraction + deposit */
    for (i = 0; i < e->bank.max_slots; i++) {
        BankSlot *s = &e->bank.slots[i];
        Track *t = &s->trk;
        int16_t cx, cy;
        uint8_t f;
        uint8_t peak = 0;
        if (!s->used || t->state == TRK_DEAD) continue;
        f = t->scale == TRK_SCALE_COARSE ? 4u : t->scale == TRK_SCALE_MEDIUM ? 2u : 1u;
        track_roi_center(t, &cx, &cy);
        extract(fv, cx, cy, t->extent, f, e->roi, &peak);
        if (peak >= 250u) t->saturated = 1;
        if (peak > e->roi_peak) e->roi_peak = peak;
        track_frame(t, &e->cfg, e->roi, cx, cy, fv->t_us);
    }

    /* 2. Every-frame 320x200 differential event front end + dense TBD ring (FR-005, FR-007) */
    if (event_frame_to_m2(fv, e->m2_scratch) == 0) {
        event_ring_push(&e->events, e->m2_scratch, fv->t_us);
        tbd_push(&e->tbd, e->m2_scratch, fv->t_us);
    }

    /* 3. Tick boundaries crossed by this frame's timestamp */
    tk = (fv->t_us - e->t0_us) / TICK_US;
    if (e->field_on && e->last_tick < tk) field_update(e, fv);
    if (e->preview_on && e->last_tick < tk) preview_update(e, fv);
    while (e->last_tick < tk) {
        e->last_tick++;
        tick(e, e->t0_us + e->last_tick * TICK_US);
    }
}

void engine_close(Engine *e) { free(e); }
