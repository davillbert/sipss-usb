#include "board.h"
#include "clock.h"
#include "stm32f405_regs.h"

/*
 * SpeedyBee F405 V3, STM32F405, HSE 8 MHz.
 * M5  = PB0, GPIO, ровный уровень на затвор. Не таймер и не DShot.
 * LED = PC8.
 * USART2 TX PA2 / RX PA3, 115200, площадки UART2.
 * BMI270: SPI1 PA5/PA6/PA7, CS PA4.
 * Барометр BMP280: I2C2 PB10/PB11.
 */

uint32_t board_millis(void)
{
    return millis();
}

void board_delay_ms(uint32_t ms)
{
    uint32_t start = millis();
    while ((millis() - start) < ms) {
    }
}

static void gpio_mode(uint32_t port, unsigned pin, unsigned mode)
{
    uint32_t v = GPIO_MODER(port);
    v &= ~(3UL << (pin * 2));
    v |= ((uint32_t)mode << (pin * 2));
    GPIO_MODER(port) = v;
}

static void gpio_af(uint32_t port, unsigned pin, unsigned af)
{
    volatile uint32_t *reg = (pin < 8) ? &GPIO_AFRL(port) : &GPIO_AFRH(port);
    unsigned shift = (pin & 7U) * 4U;
    uint32_t v = *reg;
    v &= ~(0xFUL << shift);
    v |= ((uint32_t)af << shift);
    *reg = v;
}

static void uart2_init(void)
{
    RCC_APB1ENR |= (1UL << 17);
    gpio_mode(GPIOA_BASE, 2, 2);
    gpio_mode(GPIOA_BASE, 3, 2);
    gpio_af(GPIOA_BASE, 2, 7);
    gpio_af(GPIOA_BASE, 3, 7);
    /* 42 MHz / 115200 = 364.58 */
    USART_BRR(USART2_BASE) = 365UL;
    USART_CR1(USART2_BASE) = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

void uart_puts(const char *text)
{
    while (*text) {
        while ((USART_SR(USART2_BASE) & USART_SR_TXE) == 0) {
        }
        USART_DR(USART2_BASE) = (uint8_t)*text++;
    }
}

int uart_getc(void)
{
    if ((USART_SR(USART2_BASE) & USART_SR_RXNE) == 0) {
        return -1;
    }
    return (int)(USART_DR(USART2_BASE) & 0xFF);
}

void gate_set(int on)
{
    (void)on; /* Bench build: no physical output activation. */
    GPIO_BSRR(GPIOB_BASE) = (1UL << 16);
}

void led_set(int on)
{
    if (on) {
        GPIO_BSRR(GPIOC_BASE) = (1UL << 8);
    } else {
        GPIO_BSRR(GPIOC_BASE) = (1UL << 24);
    }
}

static uint8_t spi1_xfer(uint8_t byte)
{
    uint32_t t = millis();
    while ((SPI_SR(SPI1_BASE) & SPI_SR_TXE) == 0) { if (millis()-t >= 10u) return 0xff; }
    SPI_DR(SPI1_BASE) = byte;
    t = millis();
    while ((SPI_SR(SPI1_BASE) & SPI_SR_RXNE) == 0) { if (millis()-t >= 10u) return 0xff; }
    return (uint8_t)SPI_DR(SPI1_BASE);
}

static void spi1_init(void)
{
    RCC_APB2ENR |= (1UL << 12);
    gpio_mode(GPIOA_BASE, 5, 2);
    gpio_mode(GPIOA_BASE, 6, 2);
    gpio_mode(GPIOA_BASE, 7, 2);
    gpio_af(GPIOA_BASE, 5, 5);
    gpio_af(GPIOA_BASE, 6, 5);
    gpio_af(GPIOA_BASE, 7, 5);
    gpio_mode(GPIOA_BASE, 4, 1);
    GPIO_BSRR(GPIOA_BASE) = (1UL << 4);
    SPI_CR1(SPI1_BASE) = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_BR_DIV32 | SPI_CR1_SPE;
}

int bmi270_read_id(uint8_t *id)
{
    GPIO_BSRR(GPIOA_BASE) = (1UL << 20);
    spi1_xfer(0x80);
    spi1_xfer(0x00);
    *id = spi1_xfer(0x00);
    GPIO_BSRR(GPIOA_BASE) = (1UL << 4);
    return *id == 0x24;
}

static int i2c2_wait(uint32_t bit)
{
    uint32_t n = 100000UL;
    while (n--) {
        if (I2C_SR1(I2C2_BASE) & I2C_SR1_AF) {
            I2C_SR1(I2C2_BASE) &= ~I2C_SR1_AF;
            I2C_CR1(I2C2_BASE) |= I2C_CR1_STOP;
            return 0;
        }
        if (I2C_SR1(I2C2_BASE) & bit) {
            return 1;
        }
    }
    return 0;
}

static int i2c2_read_reg(uint8_t addr7, uint8_t reg, uint8_t *value)
{
    I2C_CR1(I2C2_BASE) |= I2C_CR1_START;
    if (!i2c2_wait(I2C_SR1_SB)) {
        return 0;
    }
    I2C_DR(I2C2_BASE) = (uint32_t)(addr7 << 1);
    if (!i2c2_wait(I2C_SR1_ADDR)) {
        return 0;
    }
    (void)I2C_SR1(I2C2_BASE);
    (void)I2C_SR2(I2C2_BASE);
    if (!i2c2_wait(I2C_SR1_TXE)) {
        return 0;
    }
    I2C_DR(I2C2_BASE) = reg;
    if (!i2c2_wait(I2C_SR1_BTF)) {
        return 0;
    }
    I2C_CR1(I2C2_BASE) |= I2C_CR1_START;
    if (!i2c2_wait(I2C_SR1_SB)) {
        return 0;
    }
    I2C_DR(I2C2_BASE) = (uint32_t)((addr7 << 1) | 1U);
    if (!i2c2_wait(I2C_SR1_ADDR)) {
        return 0;
    }
    I2C_CR1(I2C2_BASE) &= ~I2C_CR1_ACK;
    (void)I2C_SR1(I2C2_BASE);
    (void)I2C_SR2(I2C2_BASE);
    I2C_CR1(I2C2_BASE) |= I2C_CR1_STOP;
    if (!i2c2_wait(I2C_SR1_RXNE)) {
        return 0;
    }
    *value = (uint8_t)I2C_DR(I2C2_BASE);
    return 1;
}

static void i2c2_init(void)
{
    RCC_APB1ENR |= (1UL << 22);
    gpio_mode(GPIOB_BASE, 10, 2);
    gpio_mode(GPIOB_BASE, 11, 2);
    GPIO_OTYPER(GPIOB_BASE) |= (1UL << 10) | (1UL << 11);
    GPIO_PUPDR(GPIOB_BASE) &= ~((3UL << 20) | (3UL << 22));
    GPIO_PUPDR(GPIOB_BASE) |= (1UL << 20) | (1UL << 22);
    gpio_af(GPIOB_BASE, 10, 4);
    gpio_af(GPIOB_BASE, 11, 4);

    I2C_CR1(I2C2_BASE) = I2C_CR1_SWRST;
    I2C_CR1(I2C2_BASE) = 0;
    I2C_CR2(I2C2_BASE) = 42UL;
    I2C_CCR(I2C2_BASE) = 210UL;
    I2C_TRISE(I2C2_BASE) = 43UL;
    I2C_CR1(I2C2_BASE) = I2C_CR1_PE;
}

int bmp280_read_id(uint8_t *id)
{
    if (i2c2_read_reg(0x76, 0xD0, id) && *id == 0x58) {
        return 1;
    }
    if (i2c2_read_reg(0x77, 0xD0, id) && *id == 0x58) {
        return 1;
    }
    return 0;
}

void board_init(void)
{
    RCC_AHB1ENR |= (1UL << 0) | (1UL << 1) | (1UL << 2);

    gate_set(0);
    gpio_mode(GPIOB_BASE, 0, 1);
    gpio_mode(GPIOC_BASE, 8, 1);
    led_set(0);

    tick_start();
    uart2_init();
    spi1_init();
    i2c2_init();
}
