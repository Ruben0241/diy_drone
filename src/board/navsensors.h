/*
 * navsensors.h - Kompass QMC5883L und Barometer DPS310 des GEP-M10-DQ an I2C1
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

bool    qmc5883l_init(void);
bool    qmc5883l_read(float gauss[3]);     /* false = kein neuer Wert, Fehler oder Messbereich ueberschritten */

/* wartet bis ca. 100 ms, wait_ms z. B. vTaskDelay */
bool    dps310_init(void (*wait_ms)(uint32_t));
bool    dps310_read(float *pressure_pa, float *temp_c);
uint8_t dps310_address(void);              /* 0x76 oder 0x77, 0 = nicht gefunden */
