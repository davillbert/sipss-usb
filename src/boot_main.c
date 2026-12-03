#include "clock.h"
#include "flash_map.h"
#include "flash_prog.h"
#include "stm32f405_regs.h"
#include "usb_cdc.h"
#include "usb_protocol.h"
#include "sipss_fields.h"

/*
 * Загрузчик SpeedyBee.
 * Первая запись самого загрузчика — кнопкой BOOT и системным DFU.
 * Дальше FW1 и FW2 приходят по USB, пока этот загрузчик держит COM-порт.
 * Окно 3 с после обычного сброса. Команда BOOT из рабочей прошивки
 * оставляет загрузчик на линии на 60 с.
 */

#define WINDOW_MS 3000UL
#define STAY_MS   60000UL
static int writing;
static uint8_t write_slot;
static uint32_t write_offset,write_size,write_crc;
static int host_busy;
static int slot_valid(const meta_t *meta, uint8_t slot);

static void uart_putc(char ch)
{
    while ((USART_SR(USART2_BASE) & USART_SR_TXE) == 0) {
    }
    USART_DR(USART2_BASE) = (uint8_t)ch;
}

static void uart_puts(const char *text)
{
    while (*text) {
        uart_putc(*text++);
    }
}

static void uart_init(void)
{
    RCC_AHB1ENR |= (1UL << 0);
    RCC_APB1ENR |= (1UL << 17);
    GPIO_MODER(GPIOA_BASE) &= ~((3UL << 4) | (3UL << 6));
    GPIO_MODER(GPIOA_BASE) |= (2UL << 4) | (2UL << 6);
    GPIO_AFRL(GPIOA_BASE) &= ~((0xFUL << 8) | (0xFUL << 12));
    GPIO_AFRL(GPIOA_BASE) |= (7UL << 8) | (7UL << 12);
    USART_BRR(USART2_BASE) = 365UL;
    USART_CR1(USART2_BASE) = USART_CR1_UE | USART_CR1_TE;
}

static uint32_t slot_base(uint8_t slot)
{
    return (slot == 2u) ? FW2_BASE : FW1_BASE;
}

static uint32_t slot_size(uint8_t slot)
{
    return (slot == 2u) ? FW2_SIZE : FW1_SIZE;
}

static int image_ok(uint32_t base, uint32_t size)
{
    uint32_t sp = *(volatile uint32_t *)base;
    uint32_t pc = *(volatile uint32_t *)(base + 4u);
    if (sp < 0x20000000UL || sp > 0x20020000UL || (sp & 7u)) {
        return 0;
    }
    if ((pc & 1u) == 0u) {
        return 0;
    }
    pc &= ~1u;
    return pc >= base && pc < (base + size);
}

static void jump_to(uint32_t base)
{
    uint32_t sp = *(volatile uint32_t *)base;
    uint32_t pc = *(volatile uint32_t *)(base + 4u);
    usb_disconnect();
    SYST_CSR = 0;
    __asm volatile ("cpsid i" ::: "memory");
    REG32(0xE000ED08UL) = base;
    REG32(0xE000ED04UL) = (1UL<<25) | (1UL<<27);
    __asm volatile ("msr msp, %0\n dsb\n isb\n bx %1" :: "r"(sp), "r"(pc) : "memory");
    __builtin_unreachable();
}

void protocol_handle(uint8_t cmd,uint8_t seq,const uint8_t *p,uint16_t pay)
{
    meta_t meta;

    host_busy = 1;
    if (fields_handle(cmd,seq,p,pay)) return;
    if (cmd==USB_CMD_STAY && !pay) { protocol_status(cmd,seq,0); return; }
    if (cmd == USB_CMD_PING) {
        uint8_t info[6];
        flash_meta_read(&meta);
        info[0] = 2;
        info[1] = (uint8_t)meta.active;
        info[2] = (uint8_t)meta.fw1_valid;
        info[3] = (uint8_t)meta.fw2_valid;
        info[4] = (uint8_t)meta.stay;
        info[5] = 0;
        protocol_reply(cmd, seq, info, 6);
        return;
    }
    if (cmd == USB_CMD_BEGIN && pay == 9u) {
        uint8_t slot = p[0];
        uint32_t size = (uint32_t)p[1] | ((uint32_t)p[2] << 8) |
                        ((uint32_t)p[3] << 16) | ((uint32_t)p[4] << 24);
        uint32_t crc = (uint32_t)p[5] | ((uint32_t)p[6] << 8) |
                       ((uint32_t)p[7] << 16) | ((uint32_t)p[8] << 24);
        if ((slot != 1u && slot != 2u) || size < 8u || size > slot_size(slot)) {
            protocol_status(cmd, seq, 1);
            return;
        }
        flash_meta_read(&meta);
        if (writing || (meta.active==slot && slot_valid(&meta,slot))) {
            protocol_status(cmd,seq,4); return;
        }
        if(slot==1) meta.fw1_valid=0; else meta.fw2_valid=0;
        if(!flash_meta_write(&meta)) { protocol_status(cmd,seq,6); return; }
        uart_puts(slot == 1u ? "erase fw1\r\n" : "erase fw2\r\n");
        if(!flash_erase_slot(slot)) { protocol_status(cmd,seq,6); return; }
        writing = 1;
        write_slot = slot;
        write_offset = 0;
        write_size = size;
        write_crc = crc;
        protocol_status(cmd, seq, 0);
        return;
    }
    if (cmd == USB_CMD_DATA && writing && pay >= 4u) {
        uint32_t offset = (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                          ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
        uint32_t n = (uint32_t)pay - 4u;
        if (offset != write_offset || n==0 || n>256 || (offset & 3u) || n>write_size-offset ||
            ((n&3u) && offset+n!=write_size) ||
            !flash_write(slot_base(write_slot) + offset, p + 4, n)) {
            writing = 0;
            protocol_status(cmd, seq, 2);
            return;
        }
        write_offset += n;
        protocol_status(cmd, seq, 0);
        return;
    }
    if (cmd == USB_CMD_END && writing && pay == 1u) {
        uint32_t base = slot_base(write_slot);
        uint32_t crc = flash_crc32(base, write_size);
        flash_meta_read(&meta);
        if (p[0] != write_slot || write_offset != write_size || crc != write_crc ||
            !image_ok(base, write_size)) {
            writing = 0;
            protocol_status(cmd, seq, 3);
            return;
        }
        if (write_slot == 1u) {
            meta.fw1_size = write_size;
            meta.fw1_crc = crc;
            meta.fw1_valid = 1;
        } else {
            meta.fw2_size = write_size;
            meta.fw2_crc = crc;
            meta.fw2_valid = 1;
        }
        if(!flash_meta_write(&meta)) { writing=0; protocol_status(cmd,seq,6); return; }
        writing = 0;
        uart_puts("image ok\r\n");
        protocol_status(cmd, seq, 0);
        return;
    }
    if (cmd == USB_CMD_ABORT) {
        writing = 0;
        protocol_status(cmd, seq, 0);
        return;
    }
    if (cmd == USB_CMD_ACTIVATE && pay == 1u) {
        flash_meta_read(&meta);
        if (!writing && slot_valid(&meta,p[0])) {
            meta.active = p[0];
            meta.stay = 0;
            if(!flash_meta_write(&meta)) { protocol_status(cmd,seq,6); return; }
            protocol_status(cmd, seq, 0);
            return;
        }
        protocol_status(cmd, seq, 4);
        return;
    }
    if (cmd == USB_CMD_RUN && pay==1 && !writing) {
        flash_meta_read(&meta);
        if (!slot_valid(&meta,p[0])) { protocol_status(cmd,seq,4); return; }
        meta.active=p[0]; meta.stay=0;
        if(!flash_meta_write(&meta)) { protocol_status(cmd,seq,6); return; }
        protocol_status(cmd,seq,0);
        jump_to(slot_base(p[0]));
    }
    if (cmd == USB_CMD_RESET && !pay && !writing) {
        protocol_status(cmd, seq, 0);
        usb_disconnect();
        REG32(0xE000ED0CUL) = 0x05FA0004UL;
        while (1) {
        }
    }
    protocol_status(cmd, seq, 5);
}

static int slot_valid(const meta_t *meta, uint8_t slot)
{
    if(slot!=1 && slot!=2) return 0;
    uint32_t size=slot==1?meta->fw1_size:meta->fw2_size;
    uint32_t crc=slot==1?meta->fw1_crc:meta->fw2_crc;
    return (slot==1?meta->fw1_valid:meta->fw2_valid) && size>=8 && size<=slot_size(slot) &&
           image_ok(slot_base(slot),size) && flash_crc32(slot_base(slot),size)==crc;
}

int main(void)
{
    meta_t meta;
    uint32_t started;
    uint32_t limit;

    RCC_AHB1ENR |= (1UL<<1);
    (void)RCC_AHB1ENR;
    GPIO_BSRR(GPIOB_BASE)=1UL<<16;
    GPIO_MODER(GPIOB_BASE)=(GPIO_MODER(GPIOB_BASE)&~3UL)|1UL;
    tick_start();
    uart_init();
    RCC_AHB1ENR |= (1UL << 2);
    GPIO_MODER(GPIOC_BASE) &= ~(3UL << 16);
    GPIO_MODER(GPIOC_BASE) |= (1UL << 16);
    usb_init();
    flash_meta_read(&meta);
    uart_puts(meta.stay ? "boot wait usb\r\n" : "boot\r\n");
    started = millis();
    limit = meta.stay ? STAY_MS : WINDOW_MS;

    for (;;) {
        protocol_poll();
        GPIO_BSRR(GPIOC_BASE) = ((millis() / 100UL) & 1UL) ? (1UL << 8) : (1UL << 24);
        if (!host_busy && (millis() - started) >= limit) {
            flash_meta_read(&meta);
            if (meta.stay) {
                meta.stay = 0;
                flash_meta_write(&meta);
            }
            if (slot_valid(&meta, (uint8_t)meta.active)) {
                uart_puts(meta.active == 2u ? "run fw2\r\n" : "run fw1\r\n");
                jump_to(slot_base((uint8_t)meta.active));
            }
            if (slot_valid(&meta, 1)) {
                meta.active=1; if(!flash_meta_write(&meta)) { host_busy=1; continue; }
                uart_puts("run fw1\r\n");
                jump_to(FW1_BASE);
            }
            if (slot_valid(&meta, 2)) {
                meta.active=2; if(!flash_meta_write(&meta)) { host_busy=1; continue; }
                uart_puts("run fw2\r\n");
                jump_to(FW2_BASE);
            }
            uart_puts("no image\r\n");
            limit = 0xFFFFFFFFu;
            host_busy = 1;
        }
    }
}
