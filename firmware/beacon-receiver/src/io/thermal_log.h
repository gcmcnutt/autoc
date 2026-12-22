/* thermal_log.h — 048 T033 1 Hz host thermal & sticky undervoltage/throttle sidecar (FR-014). */
#ifndef BEACON_THERMAL_LOG_H
#define BEACON_THERMAL_LOG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct BcnThermalLog BcnThermalLog;

/* Open <clip>.thermal.csv (replacing .bcnr with .thermal.csv) and start ~1 Hz background sampling.
 * Prints an immediate stderr WARNING if any new sticky throttle/undervoltage bit appears. */
int  bcn_thermal_open(BcnThermalLog **out, const char *bcnr_path);
void bcn_thermal_close(BcnThermalLog *tl);

#ifdef __cplusplus
}
#endif
#endif /* BEACON_THERMAL_LOG_H */
