#pragma once

#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))

#define PERIPH_BASE     0x40000000UL
#define AHB1PERIPH_BASE (PERIPH_BASE + 0x00020000UL)
#define APB1PERIPH_BASE PERIPH_BASE
#define APB2PERIPH_BASE (PERIPH_BASE + 0x00010000UL)

#define RCC_BASE        (AHB1PERIPH_BASE + 0x3800UL)
#define FLASH_R_BASE    (AHB1PERIPH_BASE + 0x3C00UL)
#define GPIOA_BASE      (AHB1PERIPH_BASE + 0x0000UL)
#define GPIOB_BASE      (AHB1PERIPH_BASE + 0x0400UL)
#define GPIOC_BASE      (AHB1PERIPH_BASE + 0x0800UL)
#define USART2_BASE     (APB1PERIPH_BASE + 0x4400UL)
#define I2C2_BASE       (APB1PERIPH_BASE + 0x5800UL)
#define SPI1_BASE       (APB2PERIPH_BASE + 0x3000UL)

#define RCC_CR          REG32(RCC_BASE + 0x00)
#define RCC_PLLCFGR     REG32(RCC_BASE + 0x04)
#define RCC_CFGR        REG32(RCC_BASE + 0x08)
#define RCC_AHB1ENR     REG32(RCC_BASE + 0x30)
#define RCC_APB1ENR     REG32(RCC_BASE + 0x40)
#define RCC_APB2ENR     REG32(RCC_BASE + 0x44)
#define RCC_AHB2ENR     REG32(RCC_BASE + 0x34)

#define FLASH_ACR       REG32(FLASH_R_BASE + 0x00)

#define GPIO_MODER(b)   REG32((b) + 0x00)
#define GPIO_OTYPER(b)  REG32((b) + 0x04)
#define GPIO_OSPEEDR(b) REG32((b) + 0x08)
#define GPIO_PUPDR(b)   REG32((b) + 0x0C)
#define GPIO_IDR(b)     REG32((b) + 0x10)
#define GPIO_ODR(b)     REG32((b) + 0x14)
#define GPIO_BSRR(b)    REG32((b) + 0x18)
#define GPIO_AFRL(b)    REG32((b) + 0x20)
#define GPIO_AFRH(b)    REG32((b) + 0x24)

#define USART_SR(b)     REG32((b) + 0x00)
#define USART_DR(b)     REG32((b) + 0x04)
#define USART_BRR(b)    REG32((b) + 0x08)
#define USART_CR1(b)    REG32((b) + 0x0C)

#define SPI_CR1(b)      REG32((b) + 0x00)
#define SPI_SR(b)       REG32((b) + 0x08)
#define SPI_DR(b)       REG32((b) + 0x0C)

#define I2C_CR1(b)      REG32((b) + 0x00)
#define I2C_DR(b)       REG32((b) + 0x10)
#define I2C_CR2(b)      REG32((b) + 0x04)
#define I2C_OAR1(b)     REG32((b) + 0x08)
#define I2C_SR1(b)      REG32((b) + 0x14)
#define I2C_SR2(b)      REG32((b) + 0x18)
#define I2C_CCR(b)      REG32((b) + 0x1C)
#define I2C_TRISE(b)    REG32((b) + 0x20)

#define RCC_CR_HSEON    (1UL << 16)
#define RCC_CR_HSERDY   (1UL << 17)
#define RCC_CR_PLLON    (1UL << 24)
#define RCC_CR_PLLRDY   (1UL << 25)

#define USART_SR_RXNE   (1UL << 5)
#define USART_SR_TXE    (1UL << 7)
#define USART_SR_TC     (1UL << 6)
#define USART_CR1_UE    (1UL << 13)
#define USART_CR1_TE    (1UL << 3)
#define USART_CR1_RE    (1UL << 2)

#define SPI_CR1_SPE     (1UL << 6)
#define SPI_CR1_BR_DIV32 (5UL << 3)
#define SPI_CR1_MSTR    (1UL << 2)
#define SPI_CR1_SSI     (1UL << 8)
#define SPI_CR1_SSM     (1UL << 9)
#define SPI_SR_RXNE     (1UL << 0)
#define SPI_SR_TXE      (1UL << 1)
#define SPI_SR_BSY      (1UL << 7)

#define I2C_CR1_PE      (1UL << 0)
#define I2C_CR1_START   (1UL << 8)
#define I2C_CR1_STOP    (1UL << 9)
#define I2C_CR1_ACK     (1UL << 10)
#define I2C_CR1_SWRST   (1UL << 15)
#define I2C_SR1_SB      (1UL << 0)
#define I2C_SR1_ADDR    (1UL << 1)
#define I2C_SR1_BTF     (1UL << 2)
#define I2C_SR1_RXNE    (1UL << 6)
#define I2C_SR1_TXE     (1UL << 7)
#define I2C_SR1_AF      (1UL << 10)

#define SYST_CSR        REG32(0xE000E010UL)
#define SYST_RVR        REG32(0xE000E014UL)
#define SYST_CVR        REG32(0xE000E018UL)
