#pragma once
#include <stdint.h>
#define PROTO_MAX 260u
void protocol_poll(void);
void protocol_reply(uint8_t cmd, uint8_t seq, const uint8_t *p, uint16_t n);
void protocol_status(uint8_t cmd, uint8_t seq, uint8_t status);
void protocol_handle(uint8_t cmd, uint8_t seq, const uint8_t *p, uint16_t n);
