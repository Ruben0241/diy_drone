#include "bmp280_calc.h"

static uint16_t u16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }

void bmp280_parse_calib(const uint8_t b[BMP280_CALIB_LEN], bmp280_calib_t *c)
{
    c->t1 = u16(&b[0]);
    c->t2 = (int16_t)u16(&b[2]);
    c->t3 = (int16_t)u16(&b[4]);
    c->p1 = u16(&b[6]);
    int16_t *p[8] = { &c->p2, &c->p3, &c->p4, &c->p5, &c->p6, &c->p7, &c->p8, &c->p9 };
    for (int k = 0; k < 8; k++) *p[k] = (int16_t)u16(&b[8 + 2 * k]);
}

/* Ganzzahlrechnung mit 64 Bit wie im Datenblatt: float haette fuer den Druck zu wenig Stellen */
void bmp280_compensate(const bmp280_calib_t *c, const uint8_t r[6], float *pressure_pa, float *temp_c)
{
    const int32_t adc_p = (int32_t)(((uint32_t)r[0] << 12) | ((uint32_t)r[1] << 4) | (r[2] >> 4));
    const int32_t adc_t = (int32_t)(((uint32_t)r[3] << 12) | ((uint32_t)r[4] << 4) | (r[5] >> 4));

    const int32_t a = (((adc_t >> 3) - ((int32_t)c->t1 * 2)) * (int32_t)c->t2) >> 11;
    const int32_t d = (adc_t >> 4) - (int32_t)c->t1;
    const int32_t t_fine = a + ((((d * d) >> 12) * (int32_t)c->t3) >> 14);
    *temp_c = (float)((t_fine * 5 + 128) >> 8) * 0.01f;

    int64_t v1 = (int64_t)t_fine - 128000;
    int64_t v2 = v1 * v1 * (int64_t)c->p6;
    v2 += v1 * (int64_t)c->p5 * 131072;
    v2 += (int64_t)c->p4 * 34359738368LL;
    v1 = ((v1 * v1 * (int64_t)c->p3) >> 8) + v1 * (int64_t)c->p2 * 4096;
    v1 = ((140737488355328LL + v1) * (int64_t)c->p1) >> 33;
    if (v1 == 0) { *pressure_pa = 0.0f; return; }         /* nav.c verwirft den Wert */
    int64_t p = 1048576 - adc_p;
    p = ((p * 2147483648LL - v2) * 3125) / v1;
    v1 = ((int64_t)c->p9 * (p >> 13) * (p >> 13)) >> 25;
    v2 = ((int64_t)c->p8 * p) >> 19;
    p = ((p + v1 + v2) >> 8) + (int64_t)c->p7 * 16;
    *pressure_pa = (float)p / 256.0f;
}
