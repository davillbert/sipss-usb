#pragma once

#include "flash_map.h"

#include <stdint.h>

void flash_meta_read(meta_t *meta);
int flash_meta_write(const meta_t *meta);
void flash_request_bootloader(void);

int flash_erase_slot(uint8_t slot);
int flash_write(uint32_t addr, const uint8_t *data, uint32_t len);
uint32_t flash_crc32(uint32_t addr, uint32_t len);

/* Dedicated journal storage only. Offsets relative to LOG_BASE. */
int flash_log_layout_ok(void);
int flash_log_read(uint32_t offset,uint8_t *out,uint32_t len);
int flash_log_program(uint32_t offset,const uint8_t *data,uint32_t len);
int flash_log_erase(void);
