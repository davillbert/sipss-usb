#pragma once
#include <stdint.h>

/* Online dynamic state from IMU and barometer.
 * World Z is up. Body +Z is up when the board is level (az ≈ +1 g at rest).
 * Tilt is the angle between the fused up-axis and body +Z.
 * vz_down is positive when altitude is decreasing.
 *
 * M5 latches when either condition has been met:
 *   fused descent faster than 10 m/s for more than 2 s (barometer + accelerometer),
 *   or fused tilt greater than 60 deg (gyroscope, accelerometer corrects drift).
 */

typedef struct {
    uint32_t stamp_ms;
    float ax_g, ay_g, az_g;
    float gx_dps, gy_dps, gz_dps;
} dyn_imu_t;

typedef struct {
    uint32_t stamp_ms;
    float pressure_pa;
} dyn_baro_t;

enum {
    DYN_H_M = 0,
    DYN_VZ_DOWN,
    DYN_H_SIGMA,
    DYN_VZ_SIGMA,
    DYN_TILT_DEG,
    DYN_TILT_SIGMA,
    DYN_DESCENT_MS,
    DYN_M5,
    DYN_REASON,
    DYN_READING_COUNT
};

/* m5_reason bits */
#define DYN_REASON_DESCENT 1u
#define DYN_REASON_TILT 2u

void dyn_state_reset(void);
void dyn_state_step(const dyn_imu_t *imu, int imu_ok,
                    const dyn_baro_t *baro, int baro_ok);

float dyn_state_h_m(void);
float dyn_state_vz_down_mps(void);
float dyn_state_h_sigma_m(void);
float dyn_state_vz_sigma_mps(void);
float dyn_state_tilt_deg(void);
float dyn_state_tilt_sigma_deg(void);
uint32_t dyn_state_descent_ms(void);
int dyn_state_m5(void);
unsigned dyn_state_reason(void);
/* 0 = follow the latched condition, 1 = force the pad on, 2 = force it off. */
int dyn_state_set_mode(uint32_t mode);
uint32_t dyn_state_mode(void);
int dyn_state_output(void);
int dyn_state_reading(unsigned index, uint32_t *bits);
