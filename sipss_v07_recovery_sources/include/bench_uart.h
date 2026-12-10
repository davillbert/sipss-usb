#pragma once
#include <stdint.h>
/* Independent TX-only laboratory data export. No RX or application commands. */
int bench_uart_set(uint32_t enabled);
uint32_t bench_uart_enabled(void);
uint32_t bench_uart_dropped(void);
uint32_t bench_uart_sent(void);
void bench_uart_poll(void);
void bench_uart_sample(const uint8_t raw[48], uint32_t committed_index);
