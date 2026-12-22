/* sidecar_meta.h — 048 T032 recording metadata sidecar writer (<clip>.meta.json, format_version=1).
 *
 * Captures NTP wall-clock UTC sync state, monotonic sensor start timestamp, build_id, config_hash,
 * sensor_mode/output_mode, and tripod placement WITHOUT altering the binary .bcnr v1 schema.
 */
#ifndef BEACON_SIDECAR_META_H
#define BEACON_SIDECAR_META_H

#include "config.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    double lat_deg;
    double lon_deg;
    double alt_m;
    double rough_az_deg;
    double rough_el_deg;
    int    valid;
} BcnTripodMeta;

/* Write <bcnr_path>.meta.json (replacing trailing .bcnr with .meta.json if present).
 * Returns 0 on success, -1 on I/O error. */
int bcn_sidecar_meta_write(const char *bcnr_path, const BcnConfig *cfg,
                           uint64_t start_sensor_t_us, const BcnTripodMeta *tripod);

#ifdef __cplusplus
}
#endif
#endif /* BEACON_SIDECAR_META_H */
