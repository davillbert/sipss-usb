#include "dyn_state.h"
#include <math.h>
#include <string.h>

/* Complementary tilt (accel + gyro) and a 2-state Kalman channel (baro + accel).
 * Model parameters are not a flight-certified calibration. Uncertainty is the
 * filter covariance, not an error against an external reference.
 *
 * Descent uses the fused vertical speed only while a barometer correction is
 * younger than 0.5 s, so accelerometer integration alone cannot complete it.
 * Tilt is the gyro-propagated up vector, pulled toward the accelerometer while
 * the specific-force magnitude stays near 1 g.
 */

static const float G0 = 9.80665f;
static const float DEG2RAD = 0.0174532925f;
static const float RAD2DEG = 57.2957795f;
static const float DESCENT_MPS = 10.f;
static const float TILT_LIMIT_DEG = 60.f;
static const float TILT_TAU_S = 0.8f;
static const float GYRO_SIGMA = 0.03f;          /* rad/s, model */
static const float TILT_MEAS_SIGMA = 0.05f;     /* rad, near 1 g */
static const float ACCEL_SIGMA = 1.5f;          /* m/s^2, model */
static const float BARO_SIGMA_PA = 3.f;
static const uint32_t DESCENT_HOLD_MS = 2000u;
static const uint32_t BARO_FRESH_MS = 500u;
static const uint32_t GAP_MS = 500u;

typedef struct {
    float g[3];
    float tilt_rad;
    float tilt_var;
    float h, v;
    float p00, p01, p11;
    float p0;
    uint32_t last_imu;
    uint32_t last_baro;
    uint32_t descent_ms;
    unsigned reason;
    uint8_t att_ready;
    uint8_t have_imu;
    uint8_t have_p0;
    uint8_t vert_ready;
    uint8_t m5;
} dyn_t;

static dyn_t S;
static uint8_t S_mode;

static int fin(float x) { return isfinite(x); }
static float clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}
static uint32_t fbits(float v)
{
    union { float f; uint32_t u; } b;
    b.f = v;
    return b.u;
}
static int imu_finite(const dyn_imu_t *m)
{
    return fin(m->ax_g) && fin(m->ay_g) && fin(m->az_g) &&
           fin(m->gx_dps) && fin(m->gy_dps) && fin(m->gz_dps);
}
static void normalize(float g[3])
{
    float n = sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
    if (!(n > 1e-6f)) {
        g[0] = 0.f;
        g[1] = 0.f;
        g[2] = 1.f;
        return;
    }
    g[0] /= n;
    g[1] /= n;
    g[2] /= n;
}
static void set_tilt_from_g(void)
{
    S.tilt_rad = acosf(clampf(S.g[2], -1.f, 1.f));
}
static void seed_attitude(float ax, float ay, float az)
{
    float n = sqrtf(ax * ax + ay * ay + az * az);
    if (!(n > 0.5f) || !fin(n)) return;
    S.g[0] = ax / n;
    S.g[1] = ay / n;
    S.g[2] = az / n;
    S.tilt_var = TILT_MEAS_SIGMA * TILT_MEAS_SIGMA;
    S.att_ready = 1;
    set_tilt_from_g();
}
static void cov_fix(void)
{
    float lim;
    if (!fin(S.p00) || !fin(S.p01) || !fin(S.p11) || S.p00 < 0.f || S.p11 < 0.f) {
        S.p00 = 4.f;
        S.p01 = 0.f;
        S.p11 = 25.f;
        return;
    }
    if (S.p00 > 1e6f) S.p00 = 1e6f;
    if (S.p11 > 1e6f) S.p11 = 1e6f;
    lim = sqrtf(S.p00 * S.p11);
    S.p01 = clampf(S.p01, -lim, lim);
}
static float baro_height(float pressure)
{
    float ratio = clampf(pressure / S.p0, 0.05f, 3.f);
    return 44330.f * (1.f - expf(0.1903f * logf(ratio)));
}
static float baro_var(float pressure)
{
    float ratio = clampf(pressure / S.p0, 0.05f, 3.f);
    float dhdp = -44330.f * 0.1903f / S.p0 * expf(-0.8097f * logf(ratio));
    float sig = dhdp * BARO_SIGMA_PA;
    float r = sig * sig;
    if (!(r > 0.04f)) r = 0.04f;
    if (r > 100.f) r = 100.f;
    return r;
}
static void propagate(uint32_t dt_ms, const dyn_imu_t *imu)
{
    float dt = (float)dt_ms * 0.001f;
    float wx = imu->gx_dps * DEG2RAD;
    float wy = imu->gy_dps * DEG2RAD;
    float wz = imu->gz_dps * DEG2RAD;
    float cx, cy, cz, an, dev, tau, gain, meas;
    float a_up, sig_th, sa2, q00, q01, q11;
    float h, v, p00, p01, p11;

    cx = wy * S.g[2] - wz * S.g[1];
    cy = wz * S.g[0] - wx * S.g[2];
    cz = wx * S.g[1] - wy * S.g[0];
    S.g[0] -= cx * dt;
    S.g[1] -= cy * dt;
    S.g[2] -= cz * dt;
    normalize(S.g);
    S.tilt_var += GYRO_SIGMA * GYRO_SIGMA * dt;

    an = sqrtf(imu->ax_g * imu->ax_g + imu->ay_g * imu->ay_g + imu->az_g * imu->az_g);
    if (an > 0.7f && an < 1.35f) {
        dev = fabsf(an - 1.f);
        tau = TILT_TAU_S * (1.f + (dev / 0.10f) * (dev / 0.10f));
        gain = dt / (tau + dt);
        S.g[0] = (1.f - gain) * S.g[0] + gain * imu->ax_g / an;
        S.g[1] = (1.f - gain) * S.g[1] + gain * imu->ay_g / an;
        S.g[2] = (1.f - gain) * S.g[2] + gain * imu->az_g / an;
        normalize(S.g);
        meas = TILT_MEAS_SIGMA * TILT_MEAS_SIGMA * (1.f + (dev / 0.10f) * (dev / 0.10f));
        S.tilt_var = (1.f - gain) * (1.f - gain) * S.tilt_var + gain * gain * meas;
    }
    if (S.tilt_var < 1e-8f) S.tilt_var = 1e-8f;
    if (S.tilt_var > 2.f) S.tilt_var = 2.f;
    set_tilt_from_g();

    a_up = G0 * (S.g[0] * imu->ax_g + S.g[1] * imu->ay_g + S.g[2] * imu->az_g - 1.f);
    if (!fin(a_up)) a_up = 0.f;
    h = S.h + S.v * dt + 0.5f * a_up * dt * dt;
    v = S.v + a_up * dt;
    p00 = S.p00 + 2.f * dt * S.p01 + dt * dt * S.p11;
    p01 = S.p01 + dt * S.p11;
    p11 = S.p11;
    sig_th = sqrtf(S.tilt_var);
    sa2 = ACCEL_SIGMA * ACCEL_SIGMA + (G0 * sig_th) * (G0 * sig_th);
    q00 = sa2 * dt * dt * dt / 3.f;
    q01 = sa2 * dt * dt / 2.f;
    q11 = sa2 * dt;
    S.h = h;
    S.v = v;
    S.p00 = p00 + q00;
    S.p01 = p01 + q01;
    S.p11 = p11 + q11;
    if (!fin(S.h) || !fin(S.v) || fabsf(S.h) > 20000.f || fabsf(S.v) > 500.f) {
        S.h = 0.f;
        S.v = 0.f;
        S.p00 = 4.f;
        S.p01 = 0.f;
        S.p11 = 25.f;
        S.descent_ms = 0;
    }
    cov_fix();
}
static void correct_baro(float pressure)
{
    float r, z, y, s, k0, k1, a, c;
    float p00, p01, p11;
    if (!S.have_p0) {
        S.p0 = pressure;
        S.h = 0.f;
        S.v = 0.f;
        S.p00 = 4.f;
        S.p01 = 0.f;
        S.p11 = 25.f;
        S.have_p0 = 1;
        return;
    }
    r = baro_var(pressure);
    z = baro_height(pressure);
    y = z - S.h;
    s = S.p00 + r;
    if (!(s > 1e-8f) || !fin(z) || !fin(y)) return;
    k0 = S.p00 / s;
    k1 = S.p01 / s;
    p00 = S.p00;
    p01 = S.p01;
    p11 = S.p11;
    S.h += k0 * y;
    S.v += k1 * y;
    a = 1.f - k0;
    c = -k1;
    S.p00 = a * a * p00 + r * k0 * k0;
    S.p01 = a * (p01 + c * p00) + r * k0 * k1;
    S.p11 = p11 + 2.f * c * p01 + c * c * p00 + r * k1 * k1;
    cov_fix();
    if (S.att_ready) S.vert_ready = 1;
}
static void account_descent(uint32_t dt_ms)
{
    uint32_t age = 0xffffffffu;
    int live;
    if (S.have_p0 && S.last_imu >= S.last_baro) age = S.last_imu - S.last_baro;
    live = S.vert_ready && age <= BARO_FRESH_MS && fin(S.v) && S.v < -DESCENT_MPS;
    if (!live) {
        S.descent_ms = 0;
        return;
    }
    if (S.descent_ms > 60000u - dt_ms) S.descent_ms = 60000u;
    else S.descent_ms += dt_ms;
}
static void latch(void)
{
    if (S.att_ready && fin(S.tilt_rad) && (S.tilt_rad * RAD2DEG) > TILT_LIMIT_DEG) {
        S.m5 = 1;
        S.reason |= DYN_REASON_TILT;
    }
    if (S.descent_ms > DESCENT_HOLD_MS) {
        S.m5 = 1;
        S.reason |= DYN_REASON_DESCENT;
    }
}

void dyn_state_reset(void) { memset(&S, 0, sizeof S); S_mode = 0; }

void dyn_state_step(const dyn_imu_t *imu, int imu_ok, const dyn_baro_t *baro, int baro_ok)
{
    int predicted = 0;
    uint32_t dt_ms = 0;
    if (!(imu_ok && imu && imu_finite(imu))) {
        S.descent_ms = 0;
    } else if (!S.have_imu) {
        S.have_imu = 1;
        S.last_imu = imu->stamp_ms;
        seed_attitude(imu->ax_g, imu->ay_g, imu->az_g);
    } else if (imu->stamp_ms < S.last_imu || imu->stamp_ms - S.last_imu > GAP_MS) {
        S.descent_ms = 0;
        S.last_imu = imu->stamp_ms;
        seed_attitude(imu->ax_g, imu->ay_g, imu->az_g);
        S.p11 += 25.f;
        cov_fix();
    } else if (imu->stamp_ms != S.last_imu) {
        dt_ms = imu->stamp_ms - S.last_imu;
        S.last_imu = imu->stamp_ms;
        if (!S.att_ready) seed_attitude(imu->ax_g, imu->ay_g, imu->az_g);
        else {
            propagate(dt_ms, imu);
            predicted = 1;
        }
    }
    if (baro_ok && baro && fin(baro->pressure_pa) &&
        baro->pressure_pa > 1000.f && baro->pressure_pa < 120000.f &&
        (!S.have_p0 || baro->stamp_ms != S.last_baro) &&
        (!S.have_p0 || baro->stamp_ms >= S.last_baro)) {
        correct_baro(baro->pressure_pa);
        S.last_baro = baro->stamp_ms;
    }
    if (predicted) account_descent(dt_ms);
    latch();
}

float dyn_state_h_m(void) { return S.h; }
float dyn_state_vz_down_mps(void) { return -S.v; }
float dyn_state_h_sigma_m(void) { return sqrtf(S.p00 > 0.f ? S.p00 : 0.f); }
float dyn_state_vz_sigma_mps(void) { return sqrtf(S.p11 > 0.f ? S.p11 : 0.f); }
float dyn_state_tilt_deg(void) { return S.att_ready ? S.tilt_rad * RAD2DEG : 0.f; }
float dyn_state_tilt_sigma_deg(void)
{
    return S.att_ready ? sqrtf(S.tilt_var) * RAD2DEG : 0.f;
}
uint32_t dyn_state_descent_ms(void) { return S.descent_ms; }
int dyn_state_m5(void) { return S.m5; }
unsigned dyn_state_reason(void) { return S.reason; }
int dyn_state_set_mode(uint32_t mode)
{
    if (mode > 2u) return 0;
    S_mode = (uint8_t)mode;
    return 1;
}
uint32_t dyn_state_mode(void) { return S_mode; }
int dyn_state_output(void)
{
    if (S_mode == 1u) return 1;
    if (S_mode == 2u) return 0;
    return S.m5;
}

int dyn_state_reading(unsigned index, uint32_t *bits)
{
    if (!bits || index >= DYN_READING_COUNT) return 0;
    switch (index) {
    case DYN_H_M:
        if (!S.have_p0) return 0;
        *bits = fbits(S.h);
        break;
    case DYN_VZ_DOWN:
        if (!S.vert_ready) return 0;
        *bits = fbits(-S.v);
        break;
    case DYN_H_SIGMA:
        if (!S.have_p0) return 0;
        *bits = fbits(dyn_state_h_sigma_m());
        break;
    case DYN_VZ_SIGMA:
        if (!S.vert_ready) return 0;
        *bits = fbits(dyn_state_vz_sigma_mps());
        break;
    case DYN_TILT_DEG:
        if (!S.att_ready) return 0;
        *bits = fbits(dyn_state_tilt_deg());
        break;
    case DYN_TILT_SIGMA:
        if (!S.att_ready) return 0;
        *bits = fbits(dyn_state_tilt_sigma_deg());
        break;
    case DYN_DESCENT_MS:
        *bits = S.descent_ms;
        break;
    case DYN_M5:
        *bits = S.m5 ? 1u : 0u;
        break;
    case DYN_REASON:
        *bits = S.reason;
        break;
    default:
        return 0;
    }
    return 1;
}
