/*
 * dps310_calc.h - Umrechnung der Rohwerte des Barometers DPS310 (Datenblatt Kap. 4.9 und 8.11)
 */
#pragma once

#include <stdint.h>

#define DPS310_COEF_LEN 18u

typedef struct { float c0, c1, c00, c10, c01, c11, c20, c21, c30; } dps310_coef_t;

void  dps310_parse_coef(const uint8_t b[DPS310_COEF_LEN], dps310_coef_t *c);
/* raw: Register 0x00..0x05 (Druck, Temperatur) bei 16-facher Ueberabtastung */
void  dps310_compensate(const dps310_coef_t *c, const uint8_t raw[6], float *pressure_pa, float *temp_c);
/* Hoehe ueber dem Ort mit Druck p0 [m], Standardatmosphaere */
float baro_altitude_m(float pressure_pa, float p0_pa);
