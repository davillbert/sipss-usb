#include "board.h"
#include "clock.h"
#include "stm32f4xx_hal.h"

/* SpeedyBee F405 V4. The silk-screen M5 pad is PC8 (Betaflight MOTOR5).
 * PB0 on this board is M3 and is left untouched. PC8 is held low until
 * gate_set(1). The LED is still not driven. */
static SPI_HandleTypeDef spi;
static I2C_HandleTypeDef i2c;
static uint8_t imu_id, baro_id, baro_addr, imu_init_ok, baro_init_ok;
static uint8_t coef[18];
static int spi_ok, i2c_ok;

uint32_t board_millis(void) { return millis(); }
void board_delay_ms(uint32_t ms) { HAL_Delay(ms); }
static void gate_gpio_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOC_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_RESET);
    g.Pin = GPIO_PIN_8;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &g);
}
void gate_set(int on)
{
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
void led_set(int on) { (void)on; }
/* Text UART is intentionally disabled in this sensor-only revision. */
void uart_puts(const char *text) { (void)text; }
int uart_getc(void) { return -1; }

static int spi_read(uint8_t reg, uint8_t *out, uint16_t n)
{
    uint8_t addr = reg | 0x80u;
    uint8_t dummy[14] = {0};
    if (!spi_ok || !n || n > sizeof dummy) return 0;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
    HAL_StatusTypeDef st = HAL_SPI_Transmit(&spi, &addr, 1, 10);
    if (st == HAL_OK) st = HAL_SPI_TransmitReceive(&spi, dummy, out, n, 10);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    return st == HAL_OK;
}
static int spi_write(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = {reg & 0x7fu, value};
    if (!spi_ok) return 0;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
    HAL_StatusTypeDef st = HAL_SPI_Transmit(&spi, tx, 2, 10);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    return st == HAL_OK;
}
static int baro_read(uint8_t addr, uint8_t reg, uint8_t *out, uint16_t n)
{
    return i2c_ok && HAL_I2C_Mem_Read(&i2c, (uint16_t)addr << 1, reg,
        I2C_MEMADD_SIZE_8BIT, out, n, 15) == HAL_OK;
}
static int baro_write(uint8_t reg, uint8_t value)
{
    return i2c_ok && HAL_I2C_Mem_Write(&i2c, (uint16_t)baro_addr << 1, reg,
        I2C_MEMADD_SIZE_8BIT, &value, 1, 15) == HAL_OK;
}
static void buses_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_SPI1_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    g.Pin = GPIO_PIN_4; g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7; g.Mode = GPIO_MODE_AF_PP;
    g.Alternate = GPIO_AF5_SPI1;
    HAL_GPIO_Init(GPIOA, &g);
    spi.Instance = SPI1; spi.Init.Mode = SPI_MODE_MASTER;
    spi.Init.Direction = SPI_DIRECTION_2LINES; spi.Init.DataSize = SPI_DATASIZE_8BIT;
    spi.Init.CLKPolarity = SPI_POLARITY_LOW; spi.Init.CLKPhase = SPI_PHASE_1EDGE;
    spi.Init.NSS = SPI_NSS_SOFT; spi.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
    spi.Init.FirstBit = SPI_FIRSTBIT_MSB; spi.Init.TIMode = SPI_TIMODE_DISABLE;
    spi.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE; spi.Init.CRCPolynomial = 7;
    spi_ok = HAL_SPI_Init(&spi) == HAL_OK;
    g.Pin = GPIO_PIN_8 | GPIO_PIN_9; g.Mode = GPIO_MODE_AF_OD;
    g.Pull = GPIO_PULLUP; g.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &g);
    i2c.Instance = I2C1; i2c.Init.ClockSpeed = 100000;
    i2c.Init.DutyCycle = I2C_DUTYCYCLE_2; i2c.Init.OwnAddress1 = 0;
    i2c.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    i2c.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE; i2c.Init.OwnAddress2 = 0;
    i2c.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE; i2c.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    i2c_ok = HAL_I2C_Init(&i2c) == HAL_OK;
}
static int init_imu(void)
{
    if (!spi_read(0x75, &imu_id, 1) || imu_id != 0x47) return 0;
    if (!spi_write(0x11, 1)) return 0; /* soft reset */
    HAL_Delay(10);
    if (!spi_read(0x75, &imu_id, 1) || imu_id != 0x47) return 0;
    /* Bank 0; 100 Hz, +/-16 g and +/-2000 deg/s, low-noise mode. */
    if (!spi_write(0x4f, 0x08) || !spi_write(0x50, 0x08) || !spi_write(0x4e, 0x0f)) return 0;
    HAL_Delay(50);
    return 1;
}
static int init_baro(void)
{
    uint8_t source, status;
    for (uint8_t a = 0x76; a <= 0x77; ++a) {
        if (baro_read(a, 0x0d, &baro_id, 1) && (baro_id & 0x0f) == 0) {
            baro_addr = a; break;
        }
    }
    if (!baro_addr) return 0;
    if (!baro_write(0x0c, 0x09)) return 0;
    HAL_Delay(40);
    uint32_t start = millis();
    do {
        if (!baro_read(baro_addr, 0x08, &status, 1)) return 0;
        if ((status & 0xc0) == 0xc0) break;
        HAL_Delay(5);
    } while (millis() - start < 200);
    if ((status & 0xc0) != 0xc0) return 0;
    if (!baro_read(baro_addr, 0x10, coef, sizeof coef) ||
        !baro_read(baro_addr, 0x28, &source, 1)) return 0;
    /* 4 Hz, one sample per measurement (no shift); coefficients' source. */
    return baro_write(0x06, 0x20) && baro_write(0x07, (source & 0x80) | 0x20) &&
           baro_write(0x09, 0x00) && baro_write(0x08, 0x07);
}
void board_init(void)
{
    gate_gpio_init();
    buses_init();
    imu_init_ok = init_imu();
    baro_init_ok = init_baro();
}
/* Legacy API names retained so the separately built GDB mock remains compatible.
 * In the real V4 bench, these report the V4 sensor initialization result. */
int bmi270_read_id(uint8_t *id) { if (id) *id = imu_id; return imu_init_ok; }
int bmp280_read_id(uint8_t *id) { if (id) *id = baro_id; return baro_init_ok; }

/* Wire format: version, flags, IDs, barometer address, reserved,
 * uptime LE32, IMU 14 raw bytes, DPS310 6 raw bytes, DPS310 18 coefficients.
 * No feedback to actuator or application state machine. */
void board_sensor_snapshot(uint8_t out[48])
{
    for (unsigned i = 0; i < 48; ++i) out[i] = 0;
    out[0] = 1; out[2] = imu_id; out[3] = baro_id; out[4] = baro_addr;
    if (imu_init_ok) out[1] |= 1;
    if (baro_init_ok) out[1] |= 2;
    uint32_t t = millis();
    for (unsigned i=0; i<4; ++i) out[6+i] = (uint8_t)(t >> (8*i));
    uint8_t status = 0;
    if (imu_init_ok && spi_read(0x2d, &status, 1) && (status & 8) &&
        spi_read(0x1d, out+10, 14)) out[1] |= 4;
    if (baro_init_ok && baro_read(baro_addr, 0x08, &status, 1) && (status & 0x30) == 0x30 &&
        baro_read(baro_addr, 0, out+24, 6)) out[1] |= 8;
    for (unsigned i=0; i<18; ++i) out[30+i] = coef[i];
}
