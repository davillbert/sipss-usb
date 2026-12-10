#ifndef SENSOR_STATS_H
#define SENSOR_STATS_H
#include <stdint.h>
#include <stdbool.h>

/* Static bench characterization only. Separate accumulator for each sensor.
 * The first dim entries are used; covariance is unbiased sample covariance.
 * No dynamic-state estimate, no actuator interface. */
#define SENSOR_STATS_MAX_DIM 3u
#define SENSOR_STATS_MAX_SAMPLES 1000000u
typedef struct {
    uint32_t n;
    uint8_t dim;
    float mean[SENSOR_STATS_MAX_DIM];
    float m2[SENSOR_STATS_MAX_DIM][SENSOR_STATS_MAX_DIM];
} sensor_stats_t;

bool sensor_stats_init(sensor_stats_t *s, uint8_t dim);
bool sensor_stats_push(sensor_stats_t *s, const float *sample);
bool sensor_stats_cov(const sensor_stats_t *s, float out[3][3]);
#endif
