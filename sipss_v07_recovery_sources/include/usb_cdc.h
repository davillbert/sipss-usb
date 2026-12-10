#pragma once

#include <stdint.h>

void usb_init(void);
void usb_poll(void);
void usb_disconnect(void);
uint32_t usb_read(uint8_t *data, uint32_t max_len);
uint32_t usb_write(const uint8_t *data, uint32_t len);
