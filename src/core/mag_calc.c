#include "mag_calc.h"

void mag_convert(mag_type_t type, const uint8_t b[6], float gauss[3])
{
    /* QMC5883L +-8 G: 3000 LSB/G, QMC5883P +-8 G: 3750 LSB/G, IST8310 14 Bit: 330 LSB/G */
    const float lsb = type == MAG_QMC5883P ? 3750.0f : type == MAG_IST8310 ? 330.0f : 3000.0f;
    for (int k = 0; k < 3; k++) {
        const int16_t v = (int16_t)(uint16_t)(b[2 * k] | ((uint16_t)b[2 * k + 1] << 8));
        gauss[k] = (float)v / lsb;
    }
    /* IST8310 liefert ein linkshaendiges System (x vorne, y rechts, z oben) */
    if (type == MAG_IST8310) gauss[1] = -gauss[1];
}
