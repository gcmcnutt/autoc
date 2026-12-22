/* config.h — runtime configuration (contracts/config-schema.md, data-model.md §6).
 *
 * CONSTITUTION VII BINDS, and it is the reason this file is verbose. There are NO in-code defaults for any
 * key. A missing key is a startup error that NAMES the key and exits 1. This is the 032 cepGateThreshold
 * failure mode — correct-looking results produced by a stale hardcoded value — and every threshold below
 * is exactly that kind of key.
 *
 * Fields that legitimately zero-init carry a "default-ok: <reason>" annotation per the principle.
 *
 * DEVIATION FROM plan.md's DEPENDENCY LIST, recorded deliberately: the plan names inih for config, but
 * core/ is specified as zero-dependency and that property is called load-bearing (plan.md §16.1). It is
 * also load-bearing in practice — the Pi and the WSL2 cross path configure with BUILD_AUTOC=OFF, which
 * never reaches the repo's inih FetchContent, and a fresh Pi would need network to get it. So the ~60-line
 * INI subset this schema needs is hand-written in config.c. inih remains the parser for the autoc side.
 */
#ifndef BEACON_CONFIG_H
#define BEACON_CONFIG_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BCN_MAX_CHIP_CANDIDATES 8
#define BCN_MAX_SCALES          3
#define BCN_PATH_MAX            256
#define BCN_ERR_MAX             256

typedef struct {
    /* ---- [camera] */
    char     sensor_mode[16];        /* 048: OV9281 sensor register mode ("640x400" | "640x200")       */
    char     camera_mode[16];        /* ISP output / FrameView mode ("320x200" | "640x400" | "640x200")*/
    uint32_t fps;
    uint32_t exposure_min_us, exposure_max_us;
    uint16_t gain_min_q8, gain_max_q8;

    /* ---- [code] */
    uint8_t  n_chips;                /* 31                                                             */
    uint32_t chip_hz_nominal_q8;
    uint32_t chip_hz_candidates_q8[BCN_MAX_CHIP_CANDIDATES];
    uint8_t  n_chip_hz_candidates;
    /* T083: track the emitter's period instead of trusting chip_hz_nominal. 0 = off (the historical
     * behaviour: the constant is believed forever and a drifting pod is invisible). */
    uint8_t  rate_track;
    uint32_t code_a_bits;            /* chip 0 in bit (n_chips-1), MSB-first — matches gold_codes.h     */
    uint32_t code_b_bits;
    uint8_t  code_mask;              /* 048: bitmask 1=A, 2=B, 3=A+B (required, 1..3)                  */
    uint32_t clock_holdover_ms;      /* 048: GlobalClock max blind holdover before UNSYNCED (ms)       */

    /* ---- [bank] */
    uint8_t  max_slots;              /* <= BCN_MAX_TRACKS                                              */
    uint16_t scale_extents[BCN_MAX_SCALES];  /* px per correlator window, coarse -> fine               */
    uint8_t  n_scales;
    uint16_t alpha_q8, beta_q8;      /* alpha-beta centering gains                                     */
    uint16_t q_lock_q8, q_drop_q8;
    /* The quality a measurement must reach to COUNT AS A FIX (set BCN_F_MEASURED_FIX and refresh
     * last_fix_us). Distinct from q_lock, which is a LIFECYCLE bar: q_lock says "this track deserves to
     * be CONFIRMED", q_fix says "this tick's position is worth believing". Before the correlator was
     * widened to 64 bits q could not carry this job -- it railed to 1.00 on 75 % of slot-ticks -- which
     * is why T085 concluded that no floor on q, corr or energy could separate good fixes from bad. On
     * honest q the separation is clean and measured (results/stage1-track-lifecycle-fixes.md). */
    uint16_t q_fix_q8;
    uint16_t lock_health_lock_q8, lock_health_drop_q8;
    uint16_t min_mod_depth_q8;         /* T085: promotion floor on energy/level (q8). 0 disables.     */
    /* These two MUST equal the spec §3.1 validity bounds. The HOLD state machine and the envelope scorer
     * read the same two numbers from the same place so they cannot drift apart. */
    uint16_t hold_max_age_ms;
    uint16_t hold_max_cep_px_q8;

    /* ---- [agc] */
    uint16_t exposure_target_lo, exposure_target_hi;
    uint8_t  integration_min_chips, integration_max_chips;
    uint8_t  roi_driven;             /* must be true in flight (spec §4/§9); loader enforces 0|1        */

    /* ---- [record] */
    char     record_mode[16];        /* continuous | ring | burst                                      */
    char     record_path[BCN_PATH_MAX];
    uint32_t ring_seconds;
    uint32_t burst_frames, burst_every;
    char     record_trigger[16];     /* manual | gpio                                                  */

    /* ---- [event] — 048 every-frame 320x200 differential event front end */
    uint8_t  event_tile_cols;        /* local noise-floor grid columns (e.g. 16)                       */
    uint8_t  event_tile_rows;        /* local noise-floor grid rows (e.g. 10)                          */
    uint16_t event_delta_floor;      /* min absolute frame-to-frame delta (ADU)                        */
    uint16_t event_floor_mul_q8;     /* local tile noise-floor multiplier (q8, e.g. 512 = 2.0x)        */
    uint16_t event_max_per_frame;    /* max sparse events kept per frame (<= 256)                      */

    /* ---- [tbd] — 048 event-seeded dual-code Beam-TBD */
    uint16_t tbd_vmax_px_s;          /* velocity-cone search bound (M2 px/s)                           */
    uint16_t tbd_vstep_px_s;         /* velocity-cone step (M2 px/s, > 0)                              */
    uint16_t tbd_max_cands;          /* candidate budget per tick per unacquired code                  */
    uint32_t tbd_min_trail_energy;   /* min along-trail differential energy guard                      */

    /* ---- [track] — 048 T084 weak-but-located scale-ladder guard */
    uint16_t track_widen_cep_q8;     /* widen aperture only when cep_q8 exceeds this (q8 M2 px)        */

    /* ---- [sched] — the cost model R3's replay virtualisation replays against */
    uint32_t acquire_cost_us_per_pass;
    uint32_t acquire_passes_max;

    /* ---- [sync] (spec §7.1.2) */
    uint8_t  fiducial_enabled;
    uint32_t fiducial_period_s;
    char     msp_uart[64];
    uint32_t msp_baud;

    /* ---- computed, not read from file (spec §16.2) */
    uint64_t config_hash;            /* over the fully-resolved config                                 */
    uint64_t build_id;
} BcnConfig;

/* Load and fully validate. Returns 0 on success. On failure returns non-zero and writes a message into
 * `err` that NAMES the offending key — the caller prints it and exits 1 (contracts/cli.md). */
int bcn_config_load(const char *path, BcnConfig *out, char *err, size_t err_len);

/* T012: stamped into every record and every recording so any artifact traces to the settings that made it.
 * bcn_config_hash is called by bcn_config_load; exposed for tests. */
uint64_t bcn_config_hash(const BcnConfig *c);
uint64_t bcn_build_id(void);

#ifdef __cplusplus
}
#endif
#endif /* BEACON_CONFIG_H */
