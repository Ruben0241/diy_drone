/*
 * navsensors.h - Kompass (QMC5883L, QMC5883P oder IST8310) und Barometer (DPS310 oder BMP280)
 *
 * Laut Shop steckt im GEP-M10-DQ ein QMC5883L oder ein IST8310. QMC5883P ist der Nachfolger des L.
 * Das Barometer wird immer an I2C1 gesucht, der Kompass an I2C1 oder I2C2 (nav_i2c).
 *
 * DPS310: im GEP-M10-DQ. Laut Betaflight-Konfiguration GEPRCF722 kann auch auf dem Board selbst
 * ein DPS310 oder BMP280 an I2C1 sitzen (an der eigenen Drohne noch nicht geprueft).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "i2c.h"

bool    mag_init(i2c_bus_t bus, void (*wait_ms)(uint32_t));
uint8_t mag_address(void);
const char *mag_name(void);
bool    mag_read(float gauss[3]);          /* false = kein neuer Wert, Fehler oder Messbereich ueberschritten */

/* wartet bis ca. 100 ms, wait_ms z. B. vTaskDelay */
bool    baro_init(void (*wait_ms)(uint32_t));
bool    baro_read(float *pressure_pa, float *temp_c);   /* false = kein neuer Wert */
uint8_t baro_address(void);                /* 0x76 oder 0x77, 0 = nicht gefunden */
const char *baro_name(void);
