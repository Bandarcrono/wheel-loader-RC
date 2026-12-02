/* BNO055 IMU on I2C1: SCL PB8 (D15), SDA PB9 (D14), address 0x28, 100 kHz, polling.
   IMU mode (gyro + accelerometer, no magnetometer): the motors disturb a compass, and we only need
   the heading relative to where "zero" was sent. Every wait has a timeout, so a loose wire never freezes the robot. */
#include <stdio.h>
#include "stm32f446xx.h"
#include "robot.h"

#define ADDR        (0x28 << 1)
#define REG_CHIP_ID 0x00                        /* reads 0xA0 */
#define REG_EUL_H   0x1A                        /* heading, 2 bytes, 16 LSB = 1 deg, grows clockwise */
#define REG_CALIB   0x35                        /* sys | gyro | acc | mag, 2 bits each, 3 = calibrated */
#define REG_OPR     0x3D
#define MODE_CONFIG 0x00
#define MODE_IMU    0x08

int bno055_ok;
static float last;                              /* last good heading, kept if a read fails */

static void delay_ms(uint32_t n)                /* CPU cycle counter, works before SysTick starts */
{
    uint32_t t0 = DWT->CYCCNT;
    while (DWT->CYCCNT - t0 < n * (F_CPU / 1000)) {}
}

/* wait until a flag in SR1 is set, max 2 ms. 0 = timeout or NACK (sensor missing) */
static int wait(uint32_t flag)
{
    uint32_t t0 = DWT->CYCCNT;
    while (!(I2C1->SR1 & flag)) {
        if (I2C1->SR1 & I2C_SR1_AF || DWT->CYCCNT - t0 > 2 * (F_CPU / 1000)) {
            I2C1->SR1 &= ~I2C_SR1_AF;
            I2C1->CR1 |= I2C_CR1_STOP;
            return 0;
        }
    }
    return 1;
}

static int start(uint8_t addr)                  /* START + address, clears ADDR is left to the caller */
{
    I2C1->CR1 |= I2C_CR1_START;
    if (!wait(I2C_SR1_SB)) return 0;
    I2C1->DR = addr;
    return wait(I2C_SR1_ADDR);
}

static int write_reg(uint8_t reg, uint8_t val)
{
    if (!start(ADDR)) return 0;
    (void)I2C1->SR2;                            /* reading SR1 then SR2 clears ADDR */
    I2C1->DR = reg;
    if (!wait(I2C_SR1_TXE)) return 0;
    I2C1->DR = val;
    if (!wait(I2C_SR1_BTF)) return 0;
    I2C1->CR1 |= I2C_CR1_STOP;
    return 1;
}

static int read_regs(uint8_t reg, uint8_t *buf, int n)
{
    if (!start(ADDR)) return 0;
    (void)I2C1->SR2;
    I2C1->DR = reg;
    if (!wait(I2C_SR1_BTF)) return 0;
    if (!start(ADDR | 1)) return 0;             /* repeated START, read */
    if (n > 1) I2C1->CR1 |= I2C_CR1_ACK; else I2C1->CR1 &= ~I2C_CR1_ACK;
    (void)I2C1->SR2;
    for (int i = 0; i < n; i++) {
        if (i == n - 1) { I2C1->CR1 &= ~I2C_CR1_ACK; I2C1->CR1 |= I2C_CR1_STOP; }   /* NACK the last byte */
        if (!wait(I2C_SR1_RXNE)) return 0;
        buf[i] = (uint8_t)I2C1->DR;
    }
    return 1;
}

void bno055_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;            /* cycle counter for delays/timeouts */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    GPIOB->MODER   |= (2u << 16) | (2u << 18);  /* PB8, PB9 alternate function */
    GPIOB->OTYPER  |= (1u << 8) | (1u << 9);    /* open drain (I2C) */
    GPIOB->PUPDR   |= (1u << 16) | (1u << 18);  /* weak pull-ups, in case the breakout has none */
    GPIOB->AFR[1]  |= (4u << 0) | (4u << 4);    /* AF4 = I2C1 */

    I2C1->CR2   = F_CPU / 1000000;              /* peripheral clock in MHz */
    I2C1->CCR   = F_CPU / (2 * 100000);         /* 100 kHz */
    I2C1->TRISE = F_CPU / 1000000 + 1;
    I2C1->CR1   = I2C_CR1_PE;

    uint8_t id = 0;
    for (int i = 0; i < 10 && id != 0xA0; i++) {   /* the BNO055 needs ~650 ms to boot after power-on */
        delay_ms(100);
        if (!read_regs(REG_CHIP_ID, &id, 1)) id = 0;
    }
    if (id != 0xA0) { printf("# BNO055 not found: heading from encoders\r\n"); return; }

    write_reg(REG_OPR, MODE_CONFIG);
    delay_ms(25);
    bno055_ok = write_reg(REG_OPR, MODE_IMU);
    delay_ms(20);
    printf(bno055_ok ? "# BNO055 ok (IMU mode)\r\n" : "# BNO055 mode write failed: heading from encoders\r\n");
}

float bno055_heading(void)
{
    uint8_t b[2];
    if (!read_regs(REG_EUL_H, b, 2)) {
        bno055_ok = 0;                          /* lost it: odometry falls back to the encoders */
        printf("# BNO055 read failed: heading from encoders\r\n");
        return last;
    }
    last = IMU_SIGN * (int16_t)(b[0] | b[1] << 8) / 16.0f * PI / 180;
    return last;
}

void bno055_print(void)
{
    uint8_t id = 0, cal = 0;
    if (!read_regs(REG_CHIP_ID, &id, 1) || !read_regs(REG_CALIB, &cal, 1)) {
        printf("# BNO055 not answering (check 3V3, GND, SCL D15, SDA D14)\r\n");
        return;
    }
    if (!bno055_ok && id == 0xA0) printf("# BNO055 answers again, but reset the board to use it\r\n");
    printf("# BNO055 id=0x%02X (want 0xA0) heading=%.1f deg  calib sys=%d gyro=%d acc=%d (3 = good)\r\n",
           id, bno055_heading() * 180 / PI, cal >> 6, (cal >> 4) & 3, (cal >> 2) & 3);
}
