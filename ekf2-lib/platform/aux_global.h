#pragma once
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif
// Single estimator instance. Call from its scheduler thread.
typedef struct {
    uint64_t timestamp_sample;
    double lat, lon;
    float alt, eph, epv;
    uint8_t lat_lon_reset_counter;
} ekf2_global_sample_t;

typedef struct {
    int control;
    float delay_ms, noise_m, gate;
} ekf2_global_params_t;

bool ekf2_global_submit(const ekf2_global_sample_t *sample);
bool ekf2_global_configure(const ekf2_global_params_t *params);
void ekf2_set_clock(uint64_t monotonic_us);
#ifdef __cplusplus
}
#endif
