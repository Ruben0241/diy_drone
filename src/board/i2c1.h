/*
 * i2c1.h - I2C1 (SCL PB8, SDA PB9), 100 kHz, blockierend mit Timeout
 *
 * Nur aus dem Navigations-Task aufrufen (nicht aus dem Regel-Task: 7 Byte dauern ca. 1 ms).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

void i2c1_init(void);      /* auch zum Wiederbeleben nach einem Busfehler */
bool i2c1_probe(uint8_t addr);
bool i2c1_write_reg(uint8_t addr, uint8_t reg, uint8_t value);
bool i2c1_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len);
