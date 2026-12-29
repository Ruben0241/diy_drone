#include "dshot_dir.h"

/* Schritte in Frames zu 1 ms */
#define T_START  20u         /* zuerst sicher "0" */
#define T_REPEAT 10u         /* wie Betaflight */
#define T_GAP    40u         /* BLHeli_S schaut nur ca. alle 10 ms nach Befehlen */
#define T_END   200u         /* Speichern im ESC abwarten */

#define DIR_BEGIN  T_START
#define DIR_END    (DIR_BEGIN + T_REPEAT)
#define SAVE_BEGIN (DIR_END + T_GAP)
#define SAVE_END   (SAVE_BEGIN + T_REPEAT)
#define ALL_END    (SAVE_END + T_END)

void dshot_dir_start(dshot_dir_t *d, int output, int dir)
{
    d->motor = (uint8_t)(output & 3);
    d->dir = (uint8_t)dir;
    d->step = 1;
}

bool dshot_dir_values(const dshot_dir_t *d, uint16_t out[4])
{
    for (int m = 0; m < 4; m++) out[m] = 0;
    const uint32_t s = d->step ? d->step - 1u : 0u;
    if (s >= DIR_BEGIN && s < DIR_END) out[d->motor] = d->dir == 2u ? DSHOT_CMD_DIR_2 : DSHOT_CMD_DIR_1;
    else if (s >= SAVE_BEGIN && s < SAVE_END) out[d->motor] = DSHOT_CMD_SAVE;
    return out[d->motor] != 0;
}

void dshot_dir_advance(dshot_dir_t *d)
{
    if (d->step && ++d->step > ALL_END) d->step = 0;
}
