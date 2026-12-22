/* thermal_log.c — 048 T033 1 Hz SoC/NVMe temp & sticky vcgencmd throttle logger (FR-014). */
#define _GNU_SOURCE
#include "thermal_log.h"

#include <dirent.h>
#include <inttypes.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

struct BcnThermalLog {
    FILE           *fp;
    pthread_t       th;
    volatile int    stop;
    uint32_t        last_throttled;
};

static double read_millic_file(const char *path)
{
    FILE *f = fopen(path, "r");
    long v = 0;
    if (!f) return -1.0;
    if (fscanf(f, "%ld", &v) != 1) { fclose(f); return -1.0; }
    fclose(f);
    return (double)v / 1000.0;
}

static double read_nvme_temp_c(void)
{
    DIR *d = opendir("/sys/class/hwmon");
    struct dirent *de;
    if (!d) return -1.0;
    while ((de = readdir(d)) != NULL) {
        char p[512], name[64];
        FILE *f;
        if (de->d_name[0] == '.') continue;
        snprintf(p, sizeof p, "/sys/class/hwmon/%s/name", de->d_name);
        f = fopen(p, "r");
        if (!f) continue;
        name[0] = '\0';
        if (fgets(name, sizeof name, f) && strncmp(name, "nvme", 4) == 0) {
            fclose(f);
            snprintf(p, sizeof p, "/sys/class/hwmon/%s/temp1_input", de->d_name);
            closedir(d);
            return read_millic_file(p);
        }
        fclose(f);
    }
    closedir(d);
    return -1.0;
}

static uint32_t read_throttled_hex(void)
{
    FILE *p = popen("vcgencmd get_throttled 2>/dev/null", "r");
    char buf[128];
    unsigned long v = 0;
    if (!p) return 0u;
    if (fgets(buf, sizeof buf, p)) {
        char *eq = strchr(buf, '=');
        if (eq) v = strtoul(eq + 1, NULL, 16);
    }
    pclose(p);
    return (uint32_t)v;
}

static void sample_once(BcnThermalLog *tl)
{
    struct timespec tw, tm;
    int64_t utc_ms;
    uint64_t mono_us;
    double soc_c, nvme_c;
    uint32_t thr;
    int newly = 0;

    clock_gettime(CLOCK_REALTIME, &tw);
    clock_gettime(CLOCK_MONOTONIC, &tm);
    utc_ms  = (int64_t)tw.tv_sec * 1000ll + (int64_t)(tw.tv_nsec / 1000000l);
    mono_us = (uint64_t)tm.tv_sec * 1000000ull + (uint64_t)(tm.tv_nsec / 1000l);
    soc_c   = read_millic_file("/sys/class/thermal/thermal_zone0/temp");
    nvme_c  = read_nvme_temp_c();
    thr     = read_throttled_hex();

    if ((thr & ~tl->last_throttled) != 0u) {
        newly = 1;
        fprintf(stderr,
                "WARNING: thermal/throttle state changed: 0x%x -> 0x%x (SoC=%.1fC NVMe=%.1fC)\n",
                tl->last_throttled, thr, soc_c, nvme_c);
    }
    tl->last_throttled |= thr;

    fprintf(tl->fp, "%" PRId64 ",%" PRIu64 ",%.1f,%.1f,0x%x,%d\n",
            utc_ms, mono_us, soc_c, nvme_c, thr, newly);
    fflush(tl->fp);
}

static void *worker(void *arg)
{
    BcnThermalLog *tl = (BcnThermalLog *)arg;
    while (!tl->stop) {
        int i;
        sample_once(tl);
        for (i = 0; i < 10 && !tl->stop; i++) usleep(100000u);
    }
    return NULL;
}

int bcn_thermal_open(BcnThermalLog **out, const char *bcnr_path)
{
    char path[512];
    size_t len;
    BcnThermalLog *tl;
    if (!out || !bcnr_path) return -1;
    len = strlen(bcnr_path);
    if (len >= 5u && strcmp(bcnr_path + len - 5u, ".bcnr") == 0) {
        snprintf(path, sizeof path, "%.*s.thermal.csv", (int)(len - 5u), bcnr_path);
    } else {
        snprintf(path, sizeof path, "%s.thermal.csv", bcnr_path);
    }
    tl = calloc(1, sizeof *tl);
    if (!tl) return -1;
    tl->fp = fopen(path, "w");
    if (!tl->fp) { free(tl); return -1; }
    fprintf(tl->fp, "# format_version=1\n");
    fprintf(tl->fp, "t_wall_utc_ms,t_mono_us,soc_temp_c,nvme_temp_c,throttled_hex,newly_throttled\n");
    fflush(tl->fp);
    if (pthread_create(&tl->th, NULL, worker, tl) != 0) {
        fclose(tl->fp);
        free(tl);
        return -1;
    }
    *out = tl;
    return 0;
}

void bcn_thermal_close(BcnThermalLog *tl)
{
    if (!tl) return;
    tl->stop = 1;
    pthread_join(tl->th, NULL);
    if (tl->fp) fclose(tl->fp);
    free(tl);
}
