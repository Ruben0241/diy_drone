#include "dps310_calc.h"
#include <math.h>

#define SCALE_16X 253952.0f

static float twos(uint32_t v, unsigned bits)
{
    return (float)((v & (1u << (bits - 1u))) ? (int32_t)v - (int32_t)(1u << bits) : (int32_t)v);
}

void dps310_parse_coef(const uint8_t b[DPS310_COEF_LEN], dps310_coef_t *c)
{
    c->c0  = twos(((uint32_t)b[0] << 4) | (b[1] >> 4), 12);
    c->c1  = twos(((uint32_t)(b[1] & 0x0Fu) << 8) | b[2], 12);
    c->c00 = twos(((uint32_t)b[3] << 12) | ((uint32_t)b[4] << 4) | (b[5] >> 4), 20);
    c->c10 = twos(((uint32_t)(b[5] & 0x0Fu) << 16) | ((uint32_t)b[6] << 8) | b[7], 20);
    c->c01 = twos(((uint32_t)b[8] << 8) | b[9], 16);
    c->c11 = twos(((uint32_t)b[10] << 8) | b[11], 16);
    c->c20 = twos(((uint32_t)b[12] << 8) | b[13], 16);
    c->c21 = twos(((uint32_t)b[14] << 8) | b[15], 16);
    c->c30 = twos(((uint32_t)b[16] << 8) | b[17], 16);
}

void dps310_compensate(const dps310_coef_t *c, const uint8_t r[6], float *pressure_pa, float *temp_c)
{
    const float p = twos(((uint32_t)r[0] << 16) | ((uint32_t)r[1] << 8) | r[2], 24) / SCALE_16X;
    const float t = twos(((uint32_t)r[3] << 16) | ((uint32_t)r[4] << 8) | r[5], 24) / SCALE_16X;
    *pressure_pa = c->c00 + p * (c->c10 + p * (c->c20 + p * c->c30)) +
                   t * c->c01 + t * p * (c->c11 + p * c->c21);
    *temp_c = 0.5f * c->c0 + c->c1 * t;
}

float baro_altitude_m(float pressure_pa, float p0_pa)
{
    if (!(pressure_pa > 0.0f) || !(p0_pa > 0.0f)) return 0.0f;
    return 44330.0f * (1.0f - powf(pressure_pa / p0_pa, 0.190295f));
}
