#include "i2c1.h"
#include "board.h"
#include "system.h"

#define SCL_PIN 8u
#define SDA_PIN 9u
#define TIMEOUT_US 3000u

/* Takt der Peripherie = PCLK1 = 54 MHz (Standard von RCC_DCKCFGR2).
 * PRESC 5 -> 9 MHz (111 ns). SCLL 47 -> 5.3 us, SCLH 39 -> 4.4 us: knapp 100 kHz.
 * SCLDEL 11 -> 1.33 us, SDADEL 2 -> 0.22 us */
#define TIMING ((5u << 28) | (11u << 20) | (2u << 16) | (39u << 8) | 47u)

static void open_drain(uint32_t pin)
{
    GPIOB->OTYPER |= 1u << pin;
}

void i2c1_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    (void)RCC->APB1ENR;
    I2C1->CR1 = 0;

    /* Haelt ein Sensor SDA fest (Reset mitten in einer Uebertragung): 9 Takte von Hand + STOP */
    gpio_write(GPIOB, SCL_PIN, true);
    gpio_write(GPIOB, SDA_PIN, true);
    gpio_config(GPIOB, SCL_PIN, GPIO_IN, 0, GPIO_PULLUP, false);
    gpio_config(GPIOB, SDA_PIN, GPIO_IN, 0, GPIO_PULLUP, false);
    open_drain(SCL_PIN);
    open_drain(SDA_PIN);
    gpio_config(GPIOB, SCL_PIN, GPIO_OUT, 0, GPIO_PULLUP, false); open_drain(SCL_PIN);
    for (int k = 0; k < 9 && !gpio_read(GPIOB, SDA_PIN); k++) {
        gpio_write(GPIOB, SCL_PIN, false); delay_us(5);
        gpio_write(GPIOB, SCL_PIN, true);  delay_us(5);
    }
    gpio_config(GPIOB, SDA_PIN, GPIO_OUT, 0, GPIO_PULLUP, false); open_drain(SDA_PIN);
    gpio_write(GPIOB, SDA_PIN, false); delay_us(5);
    gpio_write(GPIOB, SDA_PIN, true);  delay_us(5);

    gpio_config(GPIOB, SCL_PIN, GPIO_AF, 4, GPIO_PULLUP, false); open_drain(SCL_PIN);
    gpio_config(GPIOB, SDA_PIN, GPIO_AF, 4, GPIO_PULLUP, false); open_drain(SDA_PIN);
    I2C1->TIMINGR = TIMING;
    I2C1->CR1 = I2C_CR1_PE;
}

/* wartet auf eines der Flags; false bei NACK, Busfehler oder Timeout */
static bool wait_flag(uint32_t flag)
{
    const uint32_t t0 = micros();
    for (;;) {
        const uint32_t isr = I2C1->ISR;
        if (isr & (I2C_ISR_NACKF | I2C_ISR_BERR | I2C_ISR_ARLO)) return false;
        if (isr & flag) return true;
        if (micros() - t0 > TIMEOUT_US) return false;
    }
}

static void clear_flags(void)
{
    I2C1->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF | I2C_ICR_OVRCF;
}

/* Fehler: STOP abwarten, sonst Peripherie zuruecksetzen */
static bool fail(void)
{
    const uint32_t t0 = micros();
    if (!(I2C1->ISR & I2C_ISR_STOPF)) I2C1->CR2 |= I2C_CR2_STOP;
    while (!(I2C1->ISR & I2C_ISR_STOPF) && micros() - t0 < 500u) { }
    I2C1->CR1 &= ~I2C_CR1_PE;                  /* loescht Zustand, TXDR und Flags */
    (void)I2C1->CR1; (void)I2C1->CR1; (void)I2C1->CR1;
    I2C1->CR1 |= I2C_CR1_PE;
    clear_flags();
    return false;
}

static bool start(uint8_t addr, uint8_t len, bool read, bool autoend)
{
    if (I2C1->ISR & I2C_ISR_BUSY && !(I2C1->ISR & I2C_ISR_TC)) return false;
    clear_flags();
    I2C1->CR2 = ((uint32_t)addr << 1) | ((uint32_t)len << I2C_CR2_NBYTES_Pos) |
                (read ? I2C_CR2_RD_WRN : 0u) | (autoend ? I2C_CR2_AUTOEND : 0u) | I2C_CR2_START;
    return true;
}

bool i2c1_probe(uint8_t addr)
{
    if (!start(addr, 0, false, true) || !wait_flag(I2C_ISR_STOPF)) return fail();
    /* STOPF kommt auch nach einem NACK */
    if (I2C1->ISR & I2C_ISR_NACKF) return fail();
    clear_flags();
    return true;
}

bool i2c1_write_reg(uint8_t addr, uint8_t reg, uint8_t value)
{
    if (!start(addr, 2, false, true)) return fail();
    if (!wait_flag(I2C_ISR_TXIS)) return fail();
    I2C1->TXDR = reg;
    if (!wait_flag(I2C_ISR_TXIS)) return fail();
    I2C1->TXDR = value;
    if (!wait_flag(I2C_ISR_STOPF)) return fail();
    clear_flags();
    return true;
}

bool i2c1_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len)
{
    if (!start(addr, 1, false, false)) return fail();
    if (!wait_flag(I2C_ISR_TXIS)) return fail();
    I2C1->TXDR = reg;
    if (!wait_flag(I2C_ISR_TC)) return fail();
    if (!start(addr, len, true, true)) return fail();     /* Repeated Start */
    for (uint8_t k = 0; k < len; k++) {
        if (!wait_flag(I2C_ISR_RXNE)) return fail();
        buf[k] = (uint8_t)I2C1->RXDR;
    }
    if (!wait_flag(I2C_ISR_STOPF)) return fail();
    clear_flags();
    return true;
}
