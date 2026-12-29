/*
 * i2c.h - I2C1 (Pads SCL PB8, SDA PB9) und I2C2 (Pads T3 PB10 = SCL, R3 PB11 = SDA), 100 kHz, blockierend mit Timeout
 *
 * Nur aus dem Navigations-Task aufrufen (nicht aus dem Regel-Task: 7 Byte dauern ca. 1 ms).
 * I2C2 teilt sich die Pads mit UART3.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum { I2C_BUS_1 = 0, I2C_BUS_2 = 1 } i2c_bus_t;

void i2c_init(i2c_bus_t bus);      /* auch zum Wiederbeleben nach einem Busfehler */
bool i2c_probe(i2c_bus_t bus, uint8_t addr);
bool i2c_write_reg(i2c_bus_t bus, uint8_t addr, uint8_t reg, uint8_t value);
bool i2c_read_regs(i2c_bus_t bus, uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len);
