/*
 * mag_calc.h - Rohwerte der Kompass-Chips in Gauss umrechnen
 *
 * Ergebnis bei allen Chips im gleichen, rechtshaendigen Achsensystem des Sensors.
 */
#pragma once

#include <stdint.h>

typedef enum { MAG_NONE = 0, MAG_QMC5883L, MAG_QMC5883P, MAG_IST8310 } mag_type_t;

/* b: X, Y, Z, je 16 Bit, tiefes Byte zuerst */
void mag_convert(mag_type_t type, const uint8_t b[6], float gauss[3]);
