#pragma once

#include <stdint.h>

/*
 * STM32F405, 1 МиБ, стирание только целыми секторами.
 *
 * 0–2   48 КиБ   загрузчик
 * 3     16 КиБ   метаданные, какой образ запускать
 * 4–6   320 КиБ  FW1
 * 7–9   384 КиБ  FW2
 * 10–11 256 КиБ журнал стенда
 */

#define BOOT_BASE          0x08000000u
#define BOOT_SIZE          (48u * 1024u)

#define META_BASE          0x0800C000u
#define META_SECTOR        3u

#define FW1_BASE           0x08010000u
#define FW1_SIZE           (320u * 1024u)
#define FW1_SECTOR_FIRST   4u
#define FW1_SECTOR_LAST    6u

#define FW2_BASE           0x08060000u
#define FW2_SIZE           (384u * 1024u)
#define FW2_SECTOR_FIRST   7u
#define FW2_SECTOR_LAST    9u

#define LOG_BASE           0x080C0000u
#define LOG_SIZE           (256u * 1024u)
#define LOG_SECTOR_FIRST   10u
#define LOG_SECTOR_LAST    11u
#define BOOT_LAYOUT_ADDR   0x0800BFFCu
#define BOOT_LAYOUT_TAG    0x37474F4Cu /* LOG7, requires matching new BOOT */

#define META_MAGIC         0x53504953u

#define USB_CMD_PING       0x01u
#define USB_CMD_BEGIN      0x10u
#define USB_CMD_DATA       0x11u
#define USB_CMD_END        0x12u
#define USB_CMD_ABORT      0x13u
#define USB_CMD_ACTIVATE   0x20u
#define USB_CMD_RESET      0x21u

typedef struct {
    uint32_t magic;
    uint32_t active;
    uint32_t fw1_size;
    uint32_t fw1_crc;
    uint32_t fw2_size;
    uint32_t fw2_crc;
    uint32_t fw1_valid;
    uint32_t fw2_valid;
    uint32_t stay;
    uint32_t crc;
} meta_t;

#define USB_CMD_BOOT       0x22u
#define USB_CMD_STAY       0x23u
#define USB_CMD_FIELD_GET  0x30u
#define USB_CMD_FIELD_SET  0x31u
#define USB_CMD_FIELD_INFO 0x32u
#define USB_CMD_SIM        0x40u
#define USB_CMD_RUN        0x24u
