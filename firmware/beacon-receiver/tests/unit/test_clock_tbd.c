/* 048 T017 — unit tests for GlobalClock holdover/state transitions, T084 weak-but-located
 * aperture stability, and shared-pixel dual-code CDMA SIC independence. */
#include "bcn_test.h"
#include "clock.h"
#include "config.h"
#include "corr.h"
#include "track.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *INI = "test_clock_tbd_tmp.ini";

static void write_ini(void)
{
    FILE *f = fopen(INI, "w");
    if (!f) { perror("fopen"); exit(2); }
    fprintf(f,
        "[camera]\nsensor_mode = 640x400\nmode = 320x200\nfps = 288\nexposure_min_us = 150\nexposure_max_us = 150\n"
        "gain_min_q8 = 256\ngain_max_q8 = 256\n"
        "[code]\nn_chips = 31\nrate_track = 1\nchip_hz_nominal = 120.75\nchip_hz_candidates = 120.75\n"
        "code_a = 0000000100011011000011001110011\ncode_b = 0100011001100111100101001011110\n"
        "code_mask = 3\nclock_holdover_ms = 5000\n"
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

int main(void)
{
    BcnConfig cfg;
    char err[256];
    GlobalClock clk;

    write_ini();
    CHECK(bcn_config_load(INI, &cfg, err, sizeof err) == 0, "load ini: %s", err);

    /* 1. GlobalClock transitions: UNSYNCED -> PHASE_LOCKED -> RATE_LOCKED -> holdover expiry -> UNSYNCED */
    clock_init(&clk, &cfg, 1000000ull);
    CHECK_EQ_U(clk.state, CLK_UNSYNCED);
    CHECK_EQ_U(clk.chip_phase, 0xFFu);
    CHECK(!clock_is_synced(&clk), "must start unsynced");

    /* Low-q witness must NOT lock phase */
    clock_observe(&clk, &cfg, 7u, 100u, 1050000ull);
    CHECK_EQ_U(clk.state, CLK_UNSYNCED);

    /* High-q witness locks phase */
    clock_observe(&clk, &cfg, 11u, 220u, 1100000ull);
    CHECK_EQ_U(clk.state, CLK_PHASE_LOCKED);
    CHECK_EQ_U(clk.chip_phase, 11u);
    CHECK(clock_is_synced(&clk), "must be synced after high-q witness");

    /* Sustained 5 s of steady observations transitions to RATE_LOCKED */
    {
        uint64_t t;
        for (t = 1150000ull; t <= 6300000ull; t += 50000ull)
            clock_observe(&clk, &cfg, 11u, 230u, t);
        CHECK_EQ_U(clk.state, CLK_RATE_LOCKED);
    }

    /* Holdover within 5000 ms stays synced; beyond 5000 ms reverts to UNSYNCED */
    clock_tick_holdover(&clk, clk.last_sync_us + 4000000ull);
    CHECK(clock_is_synced(&clk), "must hold sync inside holdover_max_us");
    clock_tick_holdover(&clk, clk.last_sync_us + 5500000ull);
    CHECK_EQ_U(clk.state, CLK_UNSYNCED);
    CHECK_EQ_U(clk.chip_phase, 0xFFu);

    /* 2. Shared-pixel dual-code CDMA SIC: equal-amplitude Code A + Code B on the EXACT SAME pixel
     * must BOTH score q >= 0.85 (218 q8) at phase 11 with zero cross-code starvation! */
    {
        int8_t ta[CORR_N], tb[CORR_N];
        int32_t bins[CORR_N];
        uint8_t cnts[CORR_N];
        CorrResult ra, rb;
        int k;
        corr_template(cfg.code_a_bits, ta);
        corr_template(cfg.code_b_bits, tb);
        for (k = 0; k < CORR_N; k++) {
            int bit_a = ta[(k + 11) % CORR_N] > 0 ? 1000 : 0;
            int bit_b = tb[(k + 11) % CORR_N] > 0 ? 1000 : 0;
            bins[k] = 5000 + bit_a + bit_b; /* DC pedestal + equal A + B */
            cnts[k] = 2u;
        }
        corr_search_cdma(bins, cnts, CORR_N, ta, tb, 0xFFu, &ra);
        corr_search_cdma(bins, cnts, CORR_N, tb, ta, 0xFFu, &rb);
        CHECK(ra.q_q8 >= 218u, "CDMA SIC Code A q_q8=%u must be >= 218 (0.85)", (unsigned)ra.q_q8);
        CHECK_EQ_U(ra.phase, 11u);
        CHECK(rb.q_q8 >= 218u, "CDMA SIC Code B q_q8=%u must be >= 218 (0.85)", (unsigned)rb.q_q8);
        CHECK_EQ_U(rb.phase, 11u);
    }

    /* 3. T084 weak-but-located aperture stability: a CONFIRMED fine-scale track with tight cep
     * (< widen_cep_q8) and weak q (< q_drop) on a measured tick MUST NOT widen! */
    {
        Track trk;
        track_seed(&trk, &cfg, 1u, TRK_SCALE_FINE, 0, 0, cfg.chip_hz_nominal_q8, 1000000ull, 1000000ull);
        trk.state = TRK_CONFIRMED;
        trk.cep_q8 = 128u;      /* 0.5 px — tightly localized (< widen_cep_q8 = 512) */
        trk.q_q8 = 60u;         /* weak correlation (< q_drop = 77) */
        trk.measured_fix = 1u;
        trk.ladder_dwell = 0u;
        CHECK(track_should_widen(&trk, &cfg) == 0,
              "T084: weak-but-tight track (cep=0.5px) must hold fine aperture, not widen");
        trk.cep_q8 = 600u;      /* > widen_cep_q8 = 512 -> NOW widening is justified */
        CHECK(track_should_widen(&trk, &cfg) == 1,
              "T084: uncertain track (cep > widen_cep_q8) must widen");
    }

    remove(INI);
    BCN_TEST_MAIN_END();
}
