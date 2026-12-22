/* sidecar_meta.c — 048 T032 <clip>.meta.json writer (contracts/sidecar-schemas.md §1). */
#define _GNU_SOURCE
#include "sidecar_meta.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <sys/timex.h>
#include <time.h>

static void make_sidecar_path(const char *bcnr_path, const char *suffix, char *out, size_t out_len)
{
    size_t len = strlen(bcnr_path);
    if (len >= 5u && strcmp(bcnr_path + len - 5u, ".bcnr") == 0) {
        snprintf(out, out_len, "%.*s%s", (int)(len - 5u), bcnr_path, suffix);
    } else {
        snprintf(out, out_len, "%s%s", bcnr_path, suffix);
    }
}

static const char *basename_only(const char *p)
{
    const char *s = strrchr(p, '/');
    return s ? s + 1 : p;
}

static int64_t wall_utc_ms(int *ntp_synced_out)
{
    struct timespec ts;
    struct timex tx;
    int synced = 0;
    clock_gettime(CLOCK_REALTIME, &ts);
    memset(&tx, 0, sizeof tx);
    if (adjtimex(&tx) >= 0) {
        synced = (tx.status & STA_UNSYNC) == 0 ? 1 : 0;
    }
    if (ntp_synced_out) *ntp_synced_out = synced;
    return (int64_t)ts.tv_sec * 1000ll + (int64_t)(ts.tv_nsec / 1000000l);
}

int bcn_sidecar_meta_write(const char *bcnr_path, const BcnConfig *cfg,
                           uint64_t start_sensor_t_us, const BcnTripodMeta *tripod)
{
    char path[512];
    FILE *f;
    int ntp_synced = 0;
    int64_t utc_ms = wall_utc_ms(&ntp_synced);
    BcnTripodMeta tp;

    if (!bcnr_path || !cfg) return -1;
    memset(&tp, 0, sizeof tp);
    if (tripod && tripod->valid) tp = *tripod;

    make_sidecar_path(bcnr_path, ".meta.json", path, sizeof path);
    f = fopen(path, "w");
    if (!f) return -1;

    fprintf(f,
        "{\n"
        "  \"format_version\": 1,\n"
        "  \"bcnr_file\": \"%s\",\n"
        "  \"build_id\": \"%016" PRIx64 "\",\n"
        "  \"config_hash\": \"%016" PRIx64 "\",\n"
        "  \"sensor_mode\": \"%s\",\n"
        "  \"output_mode\": \"%s\",\n"
        "  \"start_wall_utc_ms\": %" PRId64 ",\n"
        "  \"ntp_synced\": %s,\n"
        "  \"start_sensor_t_us\": %" PRIu64 ",\n"
        "  \"tripod\": {\n"
        "    \"lat_deg\": %.6f,\n"
        "    \"lon_deg\": %.6f,\n"
        "    \"alt_m\": %.2f,\n"
        "    \"rough_az_deg\": %.2f,\n"
        "    \"rough_el_deg\": %.2f\n"
        "  },\n"
        "  \"offline_fit\": null\n"
        "}\n",
        basename_only(bcnr_path),
        cfg->build_id,
        cfg->config_hash,
        cfg->sensor_mode,
        cfg->camera_mode,
        utc_ms,
        ntp_synced ? "true" : "false",
        start_sensor_t_us,
        tp.lat_deg, tp.lon_deg, tp.alt_m, tp.rough_az_deg, tp.rough_el_deg);

    fclose(f);
    return 0;
}
