#pragma once
#include <stdint.h>
#define SENSOR_PACKET_SIZE 48u
/* Pure conversion, independent of the hardware. Validity is per sensor. */
typedef struct {
    uint32_t stamp_ms;
    uint8_t imu_valid, baro_valid;
    float imu_temp_c, ax_g, ay_g, az_g, gx_dps, gy_dps, gz_dps;
    float baro_temp_c, pressure_pa;
} sensor_values_t;
void sensor_decode_raw(const uint8_t raw[SENSOR_PACKET_SIZE], sensor_values_t *v);
void sensor_bench_poll(void);
void sensor_bench_init(void);
typedef struct {
    sensor_values_t imu;
    sensor_values_t baro;
    uint8_t imu_fresh;
    uint8_t baro_fresh;
} sensor_latest_t;
void sensor_bench_latest(sensor_latest_t *out);
void sensor_bench_snapshot(uint8_t out[SENSOR_PACKET_SIZE]);
int sensor_bench_value(unsigned index, uint32_t *bits);
uint32_t sensor_bench_rate(void);
int sensor_bench_set_rate(uint32_t hz);
