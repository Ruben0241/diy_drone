#include "i2c.h"
#include "board.h"
#include "system.h"

typedef struct { I2C_TypeDef *regs; uint32_t rcc_bit, scl, sda; } i2c_hw_t;

/* beide an GPIOB, AF4 */
static const i2c_hw_t hw[] = {
    [I2C_BUS_1] = { I2C1, RCC_APB1ENR_I2C1EN,  8u,  9u },
    [I2C_BUS_2] = { I2C2, RCC_APB1ENR_I2C2EN, 10u, 11u },
};

#define TIMEOUT_US 3000u

/* Takt der Peripherie = PCLK1 = 54 MHz (Standard von RCC_DCKCFGR2).
 * PRESC 5 -> 9 MHz (111 ns). SCLL 47 -> 5.3 us, SCLH 39 -> 4.4 us: knapp 100 kHz.
 * SCLDEL 11 -> 1.33 us, SDADEL 2 -> 0.22 us */
#define TIMING ((5u << 28) | (11u << 20) | (2u << 16) | (39u << 8) | 47u)

static void open_drain(uint32_t pin)
{
    GPIOB->OTYPER |= 1u << pin;
}

void i2c_init(i2c_bus_t bus)
{
    I2C_TypeDef *const i2c = hw[bus].regs;
    const uint32_t scl = hw[bus].scl, sda = hw[bus].sda;
    RCC->APB1ENR |= hw[bus].rcc_bit;
    (void)RCC->APB1ENR;
    i2c->CR1 = 0;

    /* Haelt ein Sensor SDA fest (Reset mitten in einer Uebertragung): 9 Takte von Hand + STOP */
    gpio_write(GPIOB, scl, true);
    gpio_write(GPIOB, sda, true);
    gpio_config(GPIOB, scl, GPIO_IN, 0, GPIO_PULLUP, false);
    gpio_config(GPIOB, sda, GPIO_IN, 0, GPIO_PULLUP, false);
    open_drain(scl);
    open_drain(sda);
    gpio_config(GPIOB, scl, GPIO_OUT, 0, GPIO_PULLUP, false); open_drain(scl);
    for (int k = 0; k < 9 && !gpio_read(GPIOB, sda); k++) {
        gpio_write(GPIOB, scl, false); delay_us(5);
        gpio_write(GPIOB, scl, true);  delay_us(5);
    }
    gpio_config(GPIOB, sda, GPIO_OUT, 0, GPIO_PULLUP, false); open_drain(sda);
    gpio_write(GPIOB, sda, false); delay_us(5);
    gpio_write(GPIOB, sda, true);  delay_us(5);

    gpio_config(GPIOB, scl, GPIO_AF, 4, GPIO_PULLUP, false); open_drain(scl);
    gpio_config(GPIOB, sda, GPIO_AF, 4, GPIO_PULLUP, false); open_drain(sda);
    i2c->TIMINGR = TIMING;
    i2c->CR1 = I2C_CR1_PE;
}

/* wartet auf eines der Flags; false bei NACK, Busfehler oder Timeout */
static bool wait_flag(I2C_TypeDef *i2c, uint32_t flag)
{
    const uint32_t t0 = micros();
    for (;;) {
        const uint32_t isr = i2c->ISR;
        if (isr & (I2C_ISR_NACKF | I2C_ISR_BERR | I2C_ISR_ARLO)) return false;
        if (isr & flag) return true;
        if (micros() - t0 > TIMEOUT_US) return false;
    }
}

static void clear_flags(I2C_TypeDef *i2c)
{
    i2c->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF | I2C_ICR_OVRCF;
}

/* Fehler: STOP abwarten, sonst Peripherie zuruecksetzen */
static bool fail(I2C_TypeDef *i2c)
{
    const uint32_t t0 = micros();
    if (!(i2c->ISR & I2C_ISR_STOPF)) i2c->CR2 |= I2C_CR2_STOP;
    while (!(i2c->ISR & I2C_ISR_STOPF) && micros() - t0 < 500u) { }
    i2c->CR1 &= ~I2C_CR1_PE;                  /* loescht Zustand, TXDR und Flags */
    (void)i2c->CR1; (void)i2c->CR1; (void)i2c->CR1;
    i2c->CR1 |= I2C_CR1_PE;
    clear_flags(i2c);
    return false;
}

static bool start(I2C_TypeDef *i2c, uint8_t addr, uint8_t len, bool read, bool autoend)
{
    if (i2c->ISR & I2C_ISR_BUSY && !(i2c->ISR & I2C_ISR_TC)) return false;
    clear_flags(i2c);
    i2c->CR2 = ((uint32_t)addr << 1) | ((uint32_t)len << I2C_CR2_NBYTES_Pos) |
                (read ? I2C_CR2_RD_WRN : 0u) | (autoend ? I2C_CR2_AUTOEND : 0u) | I2C_CR2_START;
    return true;
}

bool i2c_probe(i2c_bus_t bus, uint8_t addr)
{
    I2C_TypeDef *const i2c = hw[bus].regs;
    if (!start(i2c, addr, 0, false, true) || !wait_flag(i2c, I2C_ISR_STOPF)) return fail(i2c);
    /* STOPF kommt auch nach einem NACK */
    if (i2c->ISR & I2C_ISR_NACKF) return fail(i2c);
    clear_flags(i2c);
    return true;
}

bool i2c_write_reg(i2c_bus_t bus, uint8_t addr, uint8_t reg, uint8_t value)
{
    I2C_TypeDef *const i2c = hw[bus].regs;
    if (!start(i2c, addr, 2, false, true)) return fail(i2c);
    if (!wait_flag(i2c, I2C_ISR_TXIS)) return fail(i2c);
    i2c->TXDR = reg;
    if (!wait_flag(i2c, I2C_ISR_TXIS)) return fail(i2c);
    i2c->TXDR = value;
    if (!wait_flag(i2c, I2C_ISR_STOPF)) return fail(i2c);
    clear_flags(i2c);
    return true;
}

bool i2c_read_regs(i2c_bus_t bus, uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len)
{
    I2C_TypeDef *const i2c = hw[bus].regs;
    if (!start(i2c, addr, 1, false, false)) return fail(i2c);
    if (!wait_flag(i2c, I2C_ISR_TXIS)) return fail(i2c);
    i2c->TXDR = reg;
    if (!wait_flag(i2c, I2C_ISR_TC)) return fail(i2c);
    if (!start(i2c, addr, len, true, true)) return fail(i2c);     /* Repeated Start */
    for (uint8_t k = 0; k < len; k++) {
        if (!wait_flag(i2c, I2C_ISR_RXNE)) return fail(i2c);
        buf[k] = (uint8_t)i2c->RXDR;
    }
    if (!wait_flag(i2c, I2C_ISR_STOPF)) return fail(i2c);
    clear_flags(i2c);
    return true;
}
