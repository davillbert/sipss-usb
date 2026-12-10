#pragma once

#include <stdint.h>

void board_init(void);
uint32_t board_millis(void);
void board_delay_ms(uint32_t ms);

void gate_set(int on);
void led_set(int on);

void uart_puts(const char *text);
int uart_getc(void);

int bmi270_read_id(uint8_t *id);
int bmp280_read_id(uint8_t *id);

/* Read-only sensor bench USB packet. */
void board_sensor_snapshot(uint8_t out[48]);
