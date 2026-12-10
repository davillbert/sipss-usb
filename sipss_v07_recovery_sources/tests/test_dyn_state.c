#include "dyn_state.h"
#include <math.h>
#include <stdio.h>

static int fails;
static void check(int cond, const char *text, int line)
{
    if (!cond) {
        printf("FAIL %d: %s\n", line, text);
        fails++;
    }
}
#define CHECK(c) check((c), #c, __LINE__)

static const float P0 = 97500.f;
static const float G0 = 9.80665f;

static float pressure_of(float h_m)
{
    float x = 1.f - h_m / 44330.f;
    return P0 * powf(x, 1.f / 0.1903f);
}

static void level_imu(dyn_imu_t *imu, uint32_t t)
{
    imu->stamp_ms = t;
    imu->ax_g = 0.f;
    imu->ay_g = 0.f;
    imu->az_g = 1.f;
    imu->gx_dps = 0.f;
    imu->gy_dps = 0.f;
    imu->gz_dps = 0.f;
}

/* IMU every 100 ms, barometer every 200 ms. h_of is upward metres. */
static void run_vertical(float seconds, float (*h_of)(float t), int free_fall, int with_baro)
{
    uint32_t t;
    float t_fall = -1.f;
    for (t = 0; t <= (uint32_t)(seconds * 1000.f + 0.5f); t += 100u) {
        dyn_imu_t imu;
        dyn_baro_t baro;
        float ts = (float)t * 0.001f;
        float th = 0.f;
        level_imu(&imu, t);
        if (free_fall) {
            if (t_fall < 0.f && ts >= 1.f) t_fall = ts;
            if (t_fall >= 0.f) {
                th = ts - t_fall;
                imu.ax_g = imu.ay_g = imu.az_g = 0.f;
            }
        }
        baro.stamp_ms = t;
        baro.pressure_pa = pressure_of(h_of ? h_of(free_fall ? th : ts) : 0.f);
        dyn_state_step(&imu, 1, &baro, with_baro && (t % 200u) == 0u);
    }
}

static float hover_h(float t) { (void)t; return 0.f; }
static float speed_h(float t) { return -12.f * t; }
static float slow_h(float t) { return -5.f * t; }
static float dive_h(float t) { return -0.5f * G0 * t * t; }

static void test_hover_and_uncertainty(void)
{
    float sig_track, sig_gap;
    uint32_t t;
    dyn_state_reset();
    run_vertical(8.f, hover_h, 0, 1);
    CHECK(fabsf(dyn_state_vz_down_mps()) < 1.f);
    CHECK(fabsf(dyn_state_h_m()) < 1.f);
    CHECK(dyn_state_tilt_deg() < 5.f);
    CHECK(!dyn_state_m5());
    sig_track = dyn_state_vz_sigma_mps();
    CHECK(sig_track < 2.f);
    CHECK(dyn_state_h_sigma_m() < 1.5f);
    for (t = 8000; t <= 11000; t += 100u) {
        dyn_imu_t imu;
        level_imu(&imu, t);
        dyn_state_step(&imu, 1, NULL, 0);
    }
    sig_gap = dyn_state_vz_sigma_mps();
    CHECK(sig_gap > sig_track);
    CHECK(!dyn_state_m5());
    printf("hover: vz=%.2f h=%.2f tilt=%.2f sig_v %.2f -> %.2f\n",
           dyn_state_vz_down_mps(), dyn_state_h_m(), dyn_state_tilt_deg(), sig_track, sig_gap);
}

static void test_thresholds(void)
{
    dyn_state_reset();
    run_vertical(15.f, slow_h, 0, 1);
    printf("5 m/s: vz=%.2f hold=%u m5=%d reason=%u\n",
           dyn_state_vz_down_mps(), dyn_state_descent_ms(), dyn_state_m5(), dyn_state_reason());
    CHECK(dyn_state_vz_down_mps() > 3.f && dyn_state_vz_down_mps() < 8.f);
    CHECK(!dyn_state_m5());

    dyn_state_reset();
    run_vertical(12.f, speed_h, 0, 1);
    printf("12 m/s: vz=%.2f hold=%u m5=%d reason=%u sig=%.2f\n",
           dyn_state_vz_down_mps(), dyn_state_descent_ms(), dyn_state_m5(),
           dyn_state_reason(), dyn_state_vz_sigma_mps());
    CHECK(dyn_state_vz_down_mps() > 10.f);
    CHECK(dyn_state_m5());
    CHECK(dyn_state_reason() & DYN_REASON_DESCENT);
    CHECK(!(dyn_state_reason() & DYN_REASON_TILT));
    {
        uint32_t t;
        float h = dyn_state_h_m();
        for (t = 12000; t <= 15000; t += 100u) {
            dyn_imu_t imu;
            dyn_baro_t baro;
            level_imu(&imu, t);
            baro.stamp_ms = t;
            baro.pressure_pa = pressure_of(h);
            dyn_state_step(&imu, 1, &baro, (t % 200u) == 0u);
        }
    }
    CHECK(dyn_state_m5());
}

static void test_short_and_disagreement(void)
{
    dyn_state_reset();
    run_vertical(2.f, speed_h, 0, 1);
    printf("short 12 m/s: vz=%.2f hold=%u m5=%d\n",
           dyn_state_vz_down_mps(), dyn_state_descent_ms(), dyn_state_m5());
    CHECK(!dyn_state_m5());

    dyn_state_reset();
    run_vertical(5.f, hover_h, 1, 1);
    printf("freefall vs flat baro: vz=%.2f m5=%d\n", dyn_state_vz_down_mps(), dyn_state_m5());
    CHECK(!dyn_state_m5());

    dyn_state_reset();
    run_vertical(6.f, dive_h, 1, 1);
    printf("freefall with baro: vz=%.2f hold=%u m5=%d reason=%u\n",
           dyn_state_vz_down_mps(), dyn_state_descent_ms(), dyn_state_m5(), dyn_state_reason());
    CHECK(dyn_state_m5());
    CHECK(dyn_state_reason() & DYN_REASON_DESCENT);
}

static void pose(uint32_t t, float tilt_deg, float rate_dps)
{
    dyn_imu_t imu;
    float th = tilt_deg * 0.0174532925f;
    imu.stamp_ms = t;
    imu.ax_g = 0.f;
    imu.ay_g = sinf(th);
    imu.az_g = cosf(th);
    imu.gx_dps = rate_dps;
    imu.gy_dps = 0.f;
    imu.gz_dps = 0.f;
    dyn_state_step(&imu, 1, NULL, 0);
}

static void test_tilt(void)
{
    uint32_t t;
    float th;
    dyn_state_reset();
    for (t = 0; t <= 1000; t += 100u) pose(t, 55.f, 0.f);
    printf("static 55: tilt=%.2f m5=%d\n", dyn_state_tilt_deg(), dyn_state_m5());
    CHECK(dyn_state_tilt_deg() > 50.f && dyn_state_tilt_deg() < 60.f);
    CHECK(!dyn_state_m5());

    dyn_state_reset();
    for (t = 0; t <= 500; t += 100u) pose(t, 65.f, 0.f);
    printf("static 65: tilt=%.2f m5=%d reason=%u\n",
           dyn_state_tilt_deg(), dyn_state_m5(), dyn_state_reason());
    CHECK(dyn_state_tilt_deg() > 60.f);
    CHECK(dyn_state_m5());
    CHECK(dyn_state_reason() & DYN_REASON_TILT);
    for (t = 600; t <= 2000; t += 100u) pose(t, 0.f, 0.f);
    CHECK(dyn_state_m5());

    dyn_state_reset();
    th = 0.f;
    for (t = 0; t <= 2000; t += 100u) {
        float rate = 0.f;
        if (t > 500 && th < 75.f) rate = 100.f;
        th += rate * 0.1f;
        if (th > 75.f) th = 75.f;
        pose(t, th, rate);
    }
    printf("gyro to 75: tilt=%.2f sig=%.2f m5=%d reason=%u\n",
           dyn_state_tilt_deg(), dyn_state_tilt_sigma_deg(), dyn_state_m5(), dyn_state_reason());
    CHECK(dyn_state_tilt_deg() > 60.f && dyn_state_tilt_deg() < 90.f);
    CHECK(dyn_state_m5());
    CHECK(dyn_state_reason() & DYN_REASON_TILT);
}

static void test_gap_breaks_hold(void)
{
    uint32_t t = 0;
    int saw = 0;
    dyn_state_reset();
    for (; t <= 8000u; t += 100u) {
        dyn_imu_t imu;
        dyn_baro_t baro;
        level_imu(&imu, t);
        baro.stamp_ms = t;
        baro.pressure_pa = pressure_of(-12.f * (float)t * 0.001f);
        dyn_state_step(&imu, 1, &baro, (t % 200u) == 0u);
        if (dyn_state_vz_down_mps() > 10.f && dyn_state_descent_ms() > 0u && !dyn_state_m5()) {
            saw = 1;
            break;
        }
    }
    CHECK(saw);
    CHECK(!dyn_state_m5());
    {
        dyn_imu_t imu;
        dyn_baro_t baro;
        level_imu(&imu, t + 800u);
        baro.stamp_ms = imu.stamp_ms;
        baro.pressure_pa = pressure_of(-12.f * (float)t * 0.001f);
        dyn_state_step(&imu, 1, &baro, 1);
    }
    printf("gap at %u ms: hold=%u m5=%d\n", t, dyn_state_descent_ms(), dyn_state_m5());
    CHECK(dyn_state_descent_ms() == 0u);
    CHECK(!dyn_state_m5());
}

static void test_reading_bits(void)
{
    uint32_t bits = 1;
    dyn_state_reset();
    CHECK(!dyn_state_reading(DYN_VZ_DOWN, &bits));
    CHECK(!dyn_state_reading(DYN_TILT_DEG, &bits));
    CHECK(dyn_state_reading(DYN_M5, &bits) && bits == 0);
    run_vertical(1.f, hover_h, 0, 1);
    CHECK(dyn_state_reading(DYN_H_M, &bits));
    CHECK(dyn_state_reading(DYN_TILT_DEG, &bits));
    CHECK(dyn_state_reading(99, &bits) == 0);
}

int main(void)
{
    test_hover_and_uncertainty();
    test_thresholds();
    test_short_and_disagreement();
    test_tilt();
    test_gap_breaks_hold();
    test_reading_bits();
    if (fails) {
        printf("%d failed\n", fails);
        return 1;
    }
    printf("OK\n");
    return 0;
}
