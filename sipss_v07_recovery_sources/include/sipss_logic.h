#pragma once

typedef enum {
    SIPSS_SELFTEST = 0,
    SIPSS_READY,
    SIPSS_ACTIVE,
    SIPSS_FAULT
} sipss_state_t;

void sipss_init(void);
void sipss_poll(void);
sipss_state_t sipss_state(void);
/* 1 when the recovery estimate has latched the M5 command. */
int sipss_recovery_gate(void);
int sipss_imu_ok(void);
int sipss_baro_ok(void);
