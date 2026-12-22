/* 048 T019 (carried from 042 T052) — cold & warm dual-code acquisition, dim-beacon-under-glint,
 * shared-pixel CDMA overlap, and high-slew moving acquisition unit tests on Engine. */
#include "bcn_test.h"
#include "config.h"
#include "corr.h"
#include "engine.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *INI = "test_acquire_tmp.ini";

static void write_ini(void)
{
    FILE *f = fopen(INI, "w");
    if (!f) { perror("fopen"); exit(2); }
    fprintf(f,
        "[camera]\nsensor_mode = 640x400\nmode = 320x200\nfps = 288\nexposure_min_us = 150\nexposure_max_us = 150\n"
        "gain_min_q8 = 256\ngain_max_q8 = 256\n"
        "[code]\nn_chips = 31\nrate_track = 1\nchip_hz_nominal = 120.75\nchip_hz_candidates = 120.75\n"
        "code_a = 0000000100011011000011001110011\ncode_b = 0100011001100111100101001011110\n"
        "code_mask = 3\nclock_holdover_ms = 60000\n"
        "[bank]\nmax_slots = 16\nscale_extents = 24,16,10\nalpha = 0.35\nbeta = 0.08\n"
        "q_lock = 0.55\nq_drop = 0.30\nq_fix = 0.75\nlock_health_lock = 0.60\nlock_health_drop = 0.35\n"
        "min_mod_depth = 0.0\nhold_max_age_ms = 150\nhold_max_cep_px = 3.0\n"
        "[agc]\nexposure_target_lo = 40\nexposure_target_hi = 200\nintegration_min_chips = 31\n"
        "integration_max_chips = 124\nroi_driven = 1\n"
        "[record]\nmode = continuous\npath = /dev/null\nring_seconds = 1\nburst_frames = 80\n"
        "burst_every = 500\ntrigger = manual\n"
        "[event]\ntile_cols = 16\ntile_rows = 10\ndelta_floor = 4\nfloor_mul_q8 = 512\nmax_events_per_frame = 64\n"
        "[tbd]\nvmax_px_s = 110\nvstep_px_s = 4\nmax_cands = 32\nmin_trail_energy = 100\n"
        "[track]\nwiden_cep_q8 = 512\n"
        "[sched]\nacquire_cost_us_per_pass = 12000\nacquire_passes_max = 2\n"
        "[sync]\nfiducial_enabled = 0\nfiducial_period_s = 10\nmsp_uart = /dev/null\nmsp_baud = 115200\n");
    fclose(f);
}

typedef struct {
    int lock_a;
    int lock_b;
    int lock_both;
    int swaps;
    int32_t exp_ax_q8, exp_ay_q8;
    int32_t exp_bx_q8, exp_by_q8;
    int check_swap;
} RecStats;

static void on_rec(const BcnRecord *rec, void *user)
{
    RecStats *st = (RecStats *)user;
    int has_a = 0, has_b = 0;
    uint8_t i;
    for (i = 0; i < rec->n_tracks; i++) {
        const BcnTrack *tr = &rec->tracks[i];
        if (!(tr->flags & BCN_F_LOCK)) continue;
        if (tr->code_id == BCN_CODE_A) {
            has_a = 1;
            if (st->check_swap) {
                int32_t dx = tr->x - st->exp_bx_q8;
                int32_t dy = tr->y - st->exp_by_q8;
                if (dx < 0) dx = -dx;
                if (dy < 0) dy = -dy;
                if (dx < (4 << 8) && dy < (4 << 8)) st->swaps++;
            }
        } else if (tr->code_id == BCN_CODE_B) {
            has_b = 1;
            if (st->check_swap) {
                int32_t dx = tr->x - st->exp_ax_q8;
                int32_t dy = tr->y - st->exp_ay_q8;
                if (dx < 0) dx = -dx;
                if (dy < 0) dy = -dy;
                if (dx < (4 << 8) && dy < (4 << 8)) st->swaps++;
            }
        }
    }
    if (has_a) st->lock_a++;
    if (has_b) st->lock_b++;
    if (has_a && has_b) st->lock_both++;
}

static void stamp_dot(uint8_t *img, int cx, int cy, int amp)
{
    int dy, dx;
    for (dy = -1; dy <= 1; dy++) {
        int y = cy + dy;
        if (y < 0 || y >= 200) continue;
        for (dx = -1; dx <= 1; dx++) {
            int x = cx + dx;
            int v;
            if (x < 0 || x >= 320) continue;
            v = (int)img[y * 320 + x] + (dx == 0 && dy == 0 ? amp : amp / 3);
            img[y * 320 + x] = (uint8_t)(v > 255 ? 255 : v);
        }
    }
}

int main(void)
{
    BcnConfig cfg;
    char err[256];
    int8_t ta[CORR_N], tb[CORR_N];
    uint8_t *buf = malloc(320 * 200);

    write_ini();
    CHECK(bcn_config_load(INI, &cfg, err, sizeof err) == 0, "load ini: %s", err);
    corr_template(cfg.code_a_bits, ta);
    corr_template(cfg.code_b_bits, tb);

    /* Case 1: Dual-code staggered entry (Code B enters t=0, Code A enters at t=1.0 s while B is
     * ALREADY confirmed) + bright static 255 ADU glints dimmer-beacon test! */
    {
        Engine *eng = NULL;
        RecStats st;
        int f;
        memset(&st, 0, sizeof st);
        st.exp_ax_q8 = (-40) << 8; st.exp_ay_q8 = (-20) << 8;
        st.exp_bx_q8 = ( 40) << 8; st.exp_by_q8 = ( 10) << 8;
        st.check_swap = 1;
        CHECK(engine_open(&eng, &cfg, on_rec, &st, err, sizeof err) == 0, "engine_open: %s", err);
        for (f = 0; f < 288 * 3; f++) {
            FrameView fv;
            uint64_t t_us = 1000000ull + (uint64_t)f * 3472ull;
            int64_t ch = corr_chip_at(t_us, 1000000ull, cfg.chip_hz_nominal_q8);
            uint8_t bit_a = ta[(ch + 11) % CORR_N] > 0;
            uint8_t bit_b = tb[(ch + 11) % CORR_N] > 0;
            memset(buf, 0, 320 * 200);
            /* 5 static 255 ADU glints brighter than our dim 40 ADU beacons! */
            stamp_dot(buf, 40, 40, 255);
            stamp_dot(buf, 280, 40, 255);
            stamp_dot(buf, 40, 160, 255);
            stamp_dot(buf, 280, 160, 255);
            stamp_dot(buf, 160, 100, 255);
            if (bit_b) stamp_dot(buf, 200, 110, 45);
            if (f >= 288 && bit_a) stamp_dot(buf, 120, 80, 45);
            memset(&fv, 0, sizeof fv);
            fv.data = buf; fv.w = 320; fv.h = 200; fv.stride = 320;
            fv.seq = (uint32_t)f; fv.t_us = t_us; fv.exposure_us = 150; fv.gain_q8 = 256;
            engine_frame(eng, &fv);
        }
        engine_close(eng);
        CHECK(st.lock_b >= 20, "Case 1: Code B must lock (%d ticks)", st.lock_b);
        CHECK(st.lock_a >= 10, "Case 1: Code A must acquire while Code B already confirmed (%d ticks)", st.lock_a);
        CHECK(st.lock_both >= 10, "Case 1: both codes must track simultaneously (%d ticks)", st.lock_both);
        CHECK_EQ_U((uint64_t)st.swaps, 0u);
    }

    /* Case 2: High-slew moving acquisition (~45 px/s ~= 25 deg/s, where static acquire scores 0%) */
    {
        Engine *eng = NULL;
        RecStats st;
        int f;
        memset(&st, 0, sizeof st);
        CHECK(engine_open(&eng, &cfg, on_rec, &st, err, sizeof err) == 0, "engine_open: %s", err);
        for (f = 0; f < 288 * 2; f++) {
            FrameView fv;
            uint64_t t_us = 2000000ull + (uint64_t)f * 3472ull;
            int64_t ch = corr_chip_at(t_us, 2000000ull, cfg.chip_hz_nominal_q8);
            uint8_t bit_b = tb[(ch + 5) % CORR_N] > 0;
            int bx = 80 + (f * 45) / 288;
            int by = 90 + (f * 12) / 288;
            memset(buf, 0, 320 * 200);
            if (bit_b) stamp_dot(buf, bx, by, 70);
            memset(&fv, 0, sizeof fv);
            fv.data = buf; fv.w = 320; fv.h = 200; fv.stride = 320;
            fv.seq = (uint32_t)f; fv.t_us = t_us; fv.exposure_us = 150; fv.gain_q8 = 256;
            engine_frame(eng, &fv);
        }
        engine_close(eng);
        CHECK(st.lock_b >= 15, "Case 2: high-slew moving cold acquisition must lock (%d ticks)", st.lock_b);
    }

    free(buf);
    remove(INI);
    BCN_TEST_MAIN_END();
}
