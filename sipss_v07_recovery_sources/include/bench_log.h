#pragma once
#include <stdint.h>
#define LOG_RECORD_SIZE 64u
#define LOG_RECORD_MAGIC 0x31474F4Cu /* LE LOG1 */
#define LOG_RAW_SIZE 48u
/* Single read-only virtual file after capture. No arbitrary-address writes. */
enum { LOG_OK=0, LOG_BAD_ARG=1, LOG_BUSY=4, LOG_UNSUPPORTED=5, LOG_IO=6, LOG_EMPTY_REQUIRED=7 };
void bench_log_init(void);
uint8_t bench_log_start(void);
void bench_log_stop(void);
uint8_t bench_log_erase(void);
void bench_log_append(const uint8_t raw[LOG_RAW_SIZE]);
uint32_t bench_log_count(void);
uint32_t bench_log_capacity(void);
uint8_t bench_log_flags(void); /* bit0 active, bit1 dirty, bit2 full, bit3 layout compatible, bit4 write error */
int bench_log_read(uint32_t offset, uint8_t *out, uint32_t len);
uint32_t bench_crc32(const uint8_t *p, uint32_t n);
