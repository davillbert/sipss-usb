#include "flash_prog.h"
#include "stm32f405_regs.h"

#define FLASH_KEYR REG32(0x40023C04UL)
#define FLASH_SR   REG32(0x40023C0CUL)
#define FLASH_CR   REG32(0x40023C10UL)

#define FLASH_KEY1 0x45670123UL
#define FLASH_KEY2 0xCDEF89ABUL
#define FLASH_SR_BSY (1UL << 16)
#define FLASH_SR_ERR (0xF2UL)
#define FLASH_CR_PG  (1UL << 0)
#define FLASH_CR_SER (1UL << 1)
#define FLASH_CR_STRT (1UL << 16)
#define FLASH_CR_LOCK (1UL << 31)

static uint32_t crc32_step(uint32_t crc, const uint8_t *data, uint32_t len)
{
    crc = ~crc;
    while (len--) {
        crc ^= *data++;
        for (int i = 0; i < 8; i++) {
            uint32_t mask = -(crc & 1UL);
            crc = (crc >> 1) ^ (0xEDB88320UL & mask);
        }
    }
    return ~crc;
}

static void flash_wait(void)
{
    while (FLASH_SR & FLASH_SR_BSY) {
    }
}

static void flash_unlock(void)
{
    if (FLASH_CR & FLASH_CR_LOCK) {
        FLASH_KEYR = FLASH_KEY1;
        FLASH_KEYR = FLASH_KEY2;
    }
    FLASH_SR = FLASH_SR_ERR;
}

static void flash_lock(void)
{
    FLASH_CR |= FLASH_CR_LOCK;
}

static int flash_erase_sector(uint32_t sector)
{
    flash_wait();
    FLASH_CR = (2UL << 8) | FLASH_CR_SER | (sector << 3);
    FLASH_CR |= FLASH_CR_STRT;
    flash_wait();
    FLASH_CR = (2UL << 8);
    return !(FLASH_SR & FLASH_SR_ERR);
}

/* Invalidate flash data/instruction caches after erase/program. */
static void flash_cache_invalidate(void)
{
    uint32_t acr=FLASH_ACR;
    FLASH_ACR=acr & ~((1UL<<9)|(1UL<<10));
    FLASH_ACR=(acr & ~((1UL<<9)|(1UL<<10))) | (1UL<<11) | (1UL<<12);
    FLASH_ACR=acr & ~((1UL<<11)|(1UL<<12));
}

static uint32_t meta_crc(const meta_t *meta)
{
    return crc32_step(0, (const uint8_t *)meta, sizeof(meta_t) - sizeof(uint32_t));
}

void flash_meta_read(meta_t *meta)
{
    const meta_t *stored = (const meta_t *)META_BASE;
    *meta = *stored;
    if (meta->magic != META_MAGIC || meta->crc != meta_crc(meta)) {
        meta->magic = 0;
        meta->active = 1;
        meta->fw1_size = 0;
        meta->fw1_crc = 0;
        meta->fw2_size = 0;
        meta->fw2_crc = 0;
        meta->fw1_valid = 0;
        meta->fw2_valid = 0;
        meta->stay = 0;
        meta->crc = 0;
    }
}

int flash_meta_write(const meta_t *meta)
{
    meta_t copy = *meta;
    const uint32_t *word;
    uint32_t addr;

    copy.magic = META_MAGIC;
    copy.crc = meta_crc(&copy);
    flash_unlock();
    if (!flash_erase_sector(META_SECTOR)) { flash_lock(); flash_cache_invalidate(); return 0; }
    addr = META_BASE;
    word = (const uint32_t *)&copy;
    for (uint32_t i = 0; i < sizeof(copy) / 4u; i++) {
        FLASH_CR = (2UL << 8) | FLASH_CR_PG;
        *(volatile uint32_t *)addr = word[i];
        flash_wait();
        FLASH_CR = (2UL << 8);
        if (FLASH_SR & FLASH_SR_ERR) { flash_lock(); flash_cache_invalidate(); return 0; }
        addr += 4u;
    }
    flash_lock();
    flash_cache_invalidate();
    return flash_crc32(META_BASE, sizeof(copy)-4u)==copy.crc &&
           *(volatile uint32_t *)(META_BASE+sizeof(copy)-4u)==copy.crc;
}

void flash_request_bootloader(void)
{
    meta_t meta;
    flash_meta_read(&meta);
    meta.stay = 1;
    flash_meta_write(&meta);
    REG32(0xE000ED0CUL) = 0x05FA0004UL;
    while (1) {
    }
}

int flash_erase_slot(uint8_t slot)
{
    if(slot!=1 && slot!=2) return 0;
    uint32_t first = (slot == 2u) ? FW2_SECTOR_FIRST : FW1_SECTOR_FIRST;
    uint32_t last = (slot == 2u) ? FW2_SECTOR_LAST : FW1_SECTOR_LAST;
    flash_unlock();
    for (uint32_t sector = first; sector <= last; sector++) {
        if (!flash_erase_sector(sector)) { flash_lock(); flash_cache_invalidate(); return 0; }
    }
    flash_lock();
    flash_cache_invalidate();
    return 1;
}

int flash_write(uint32_t addr, const uint8_t *data, uint32_t len)
{
    uint8_t buf[4];
    uint32_t i = 0;

    flash_unlock();
    while (i < len) {
        uint32_t n = len - i;
        uint32_t word;
        if (n > 4u) {
            n = 4u;
        }
        buf[0] = buf[1] = buf[2] = buf[3] = 0xFF;
        for (uint32_t b = 0; b < n; b++) {
            buf[b] = data[i + b];
        }
        word = (uint32_t)buf[0] | ((uint32_t)buf[1] << 8) |
               ((uint32_t)buf[2] << 16) | ((uint32_t)buf[3] << 24);
        FLASH_CR = (2UL << 8) | FLASH_CR_PG;
        *(volatile uint32_t *)(addr + i) = word;
        flash_wait();
        if (FLASH_SR & FLASH_SR_ERR) {
            FLASH_SR = FLASH_SR_ERR;
            FLASH_CR = (2UL << 8);
            flash_lock();
            flash_cache_invalidate();
            return 0;
        }
        FLASH_CR = (2UL << 8);
        i += n;
    }
    flash_lock();
    flash_cache_invalidate();
    return 1;
}

uint32_t flash_crc32(uint32_t addr, uint32_t len)
{
    return crc32_step(0, (const uint8_t *)addr, len);
}

int flash_log_layout_ok(void) {
    return *(const volatile uint32_t *)BOOT_LAYOUT_ADDR==BOOT_LAYOUT_TAG;
}
int flash_log_read(uint32_t offset,uint8_t *out,uint32_t len) {
    if(!flash_log_layout_ok()||offset>LOG_SIZE||len>LOG_SIZE-offset)return 0;
    const volatile uint8_t *p=(const volatile uint8_t *)(LOG_BASE+offset);
    for(uint32_t i=0;i<len;i++)out[i]=p[i];
    return 1;
}
int flash_log_program(uint32_t offset,const uint8_t *data,uint32_t len) {
    if(!flash_log_layout_ok()||!len||((offset|len)&3u)||offset>LOG_SIZE||len>LOG_SIZE-offset)return 0;
    const volatile uint8_t *p=(const volatile uint8_t *)(LOG_BASE+offset);
    for(uint32_t i=0;i<len;i++)if(p[i]!=0xffu)return 0;
    return flash_write(LOG_BASE+offset,data,len);
}
int flash_log_erase(void) {
    if(!flash_log_layout_ok())return 0;
    flash_unlock();
    for(uint32_t s=LOG_SECTOR_FIRST;s<=LOG_SECTOR_LAST;s++) {
        if(!flash_erase_sector(s)){flash_lock();flash_cache_invalidate();return 0;}
    }
    flash_lock();flash_cache_invalidate();return 1;
}
