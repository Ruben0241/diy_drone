/*
 * dshot_dir.h - Drehrichtung eines Motors im ESC umstellen und dort speichern
 *
 * DShot-Befehle 7/8 (Drehrichtung 1/2) und 12 (speichern). BLHeli_S braucht jeden Befehl mindestens
 * 7-mal hintereinander mit gesetztem Telemetrie-Bit und fuehrt ihn aus, sobald der Motor steht.
 * Dazwischen "0", damit er genau einmal ausgefuehrt wird.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define DSHOT_CMD_DIR_1  7u
#define DSHOT_CMD_DIR_2  8u
#define DSHOT_CMD_SAVE  12u

typedef struct {
    uint16_t step;           /* 0 = nicht aktiv */
    uint8_t  motor;          /* Ausgang 0..3 */
    uint8_t  dir;            /* 1 oder 2 */
} dshot_dir_t;

void dshot_dir_start(dshot_dir_t *d, int output, int dir);
/* Ein gesendetes Frame (1 kHz): schreibt die vier Werte, true = Telemetrie-Bit setzen */
bool dshot_dir_values(const dshot_dir_t *d, uint16_t out[4]);
/* nach dem Senden aufrufen */
void dshot_dir_advance(dshot_dir_t *d);
