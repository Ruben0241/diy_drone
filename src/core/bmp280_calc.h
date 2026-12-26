/*
 * bmp280_calc.h - Umrechnung der Rohwerte des Barometers BMP280 (Bosch-Datenblatt, Kap. 3.11 und 8.1)
 */
#pragma once

#include <stdint.h>

#define BMP280_CALIB_LEN 24u     /* Register 0x88 ... 0x9F */

typedef struct { uint16_t t1; int16_t t2, t3; uint16_t p1; int16_t p2, p3, p4, p5, p6, p7, p8, p9; } bmp280_calib_t;

void bmp280_parse_calib(const uint8_t b[BMP280_CALIB_LEN], bmp280_calib_t *c);
/* r = Register 0xF7 ... 0xFC (Druck, Temperatur; je 20 Bit) */
void bmp280_compensate(const bmp280_calib_t *c, const uint8_t r[6], float *pressure_pa, float *temp_c);
