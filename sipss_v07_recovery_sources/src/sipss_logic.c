#include "sipss_logic.h"
#include "board.h"
#include "flash_prog.h"

/* Sensor identity, then the level on SpeedyBee pad M5 (PC8).
 * The pad stays low through SELFTEST. After that it follows the estimate
 * unless the console selects m5 on or m5 off. */

static sipss_state_t g_state = SIPSS_SELFTEST;
static uint32_t g_t0;
static int g_imu_ok;
static int g_baro_ok;

sipss_state_t sipss_state(void)
{
    return g_state;
}

static void report_state(const char *name)
{
    uart_puts("state ");
    uart_puts(name);
    uart_puts("\r\n");
}

void sipss_init(void)
{
    uint8_t id = 0;
    g_t0 = board_millis();
    g_state = SIPSS_SELFTEST;
    gate_set(0);
    g_imu_ok = bmi270_read_id(&id);
    uart_puts(g_imu_ok ? "imu ok\r\n" : "imu missing\r\n");
    g_baro_ok = bmp280_read_id(&id);
    uart_puts(g_baro_ok ? "barometer ok\r\n" : "barometer missing\r\n");
    uart_puts("USB diagnostic bench\r\n");
}

/* Used when this file is linked without recovery_run.c (GDB lab). */
__attribute__((weak)) int sipss_recovery_gate(void)
{
    return 0;
}

void sipss_poll(void)
{
    int fire;
    if (g_state == SIPSS_SELFTEST && (board_millis() - g_t0) >= 300UL) {
        g_state = SIPSS_READY;
        report_state("READY");
    }
    fire = sipss_recovery_gate();
    if (g_state == SIPSS_SELFTEST) {
        gate_set(0);
        led_set(((board_millis() / 500UL) & 1UL) != 0);
    } else if (fire) {
        g_state = SIPSS_ACTIVE;
        gate_set(1);
        led_set(1);
    } else {
        if (g_state == SIPSS_ACTIVE) g_state = SIPSS_READY;
        gate_set(0);
        led_set(((board_millis() / 500UL) & 1UL) != 0);
    }
}

int sipss_imu_ok(void) { return g_imu_ok; }
int sipss_baro_ok(void) { return g_baro_ok; }
