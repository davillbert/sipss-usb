#include "sipss_logic.h"
#include "dyn_state.h"
#include "sensor_bench.h"

/* Strong definition. The GDB lab links sipss_logic.c without this file, so its
 * weak sipss_recovery_gate() stays at zero and does not ask for the pad. */
int sipss_recovery_gate(void)
{
    sensor_latest_t latest;
    dyn_imu_t imu;
    dyn_baro_t baro;
    sensor_bench_latest(&latest);
    imu.stamp_ms = latest.imu.stamp_ms;
    imu.ax_g = latest.imu.ax_g;
    imu.ay_g = latest.imu.ay_g;
    imu.az_g = latest.imu.az_g;
    imu.gx_dps = latest.imu.gx_dps;
    imu.gy_dps = latest.imu.gy_dps;
    imu.gz_dps = latest.imu.gz_dps;
    baro.stamp_ms = latest.baro.stamp_ms;
    baro.pressure_pa = latest.baro.pressure_pa;
    dyn_state_step(&imu, latest.imu_fresh, &baro, latest.baro_fresh);
    return dyn_state_output();
}
