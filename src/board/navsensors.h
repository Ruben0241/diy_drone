/*
 * navsensors.h - Kompass QMC5883L und Barometer (DPS310 oder BMP280) an I2C1
 *
 * DPS310: im GEP-M10-DQ. Laut Betaflight-Konfiguration GEPRCF722 kann auch auf dem Board selbst
 * ein DPS310 oder BMP280 an I2C1 sitzen (an der eigenen Drohne noch nicht geprueft).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

bool    qmc5883l_init(void);
bool    qmc5883l_read(float gauss[3]);     /* false = kein neuer Wert, Fehler oder Messbereich ueberschritten */

/* wartet bis ca. 100 ms, wait_ms z. B. vTaskDelay */
bool    baro_init(void (*wait_ms)(uint32_t));
bool    baro_read(float *pressure_pa, float *temp_c);   /* false = kein neuer Wert */
uint8_t baro_address(void);                /* 0x76 oder 0x77, 0 = nicht gefunden */
const char *baro_name(void);
