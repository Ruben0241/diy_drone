/*
 * nav.h - Navigation: Startpunkt ("Home"), Distanz, Richtung, Kompasskurs, Hoehe
 *
 * GPS und Kompass werden nur gemessen und aufgezeichnet. Die Barometerhoehe verwendet
 * die Flugsteuerung fuer Hoehe halten und Safe Landing (alt.h), sobald ein Schalter gesetzt ist.
 *
 * Winkel: 0 = Norden, im Uhrzeigersinn (90 = Osten), Bereich 0 ... 360.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "ubx.h"

#define NAV_GPS_TIMEOUT_MS   500u
#define NAV_MAG_TIMEOUT_MS   300u
#define NAV_BARO_TIMEOUT_MS  300u
/* Mindestanforderung fuer den Startpunkt */
#define NAV_HOME_MIN_SATS    8u
#define NAV_HOME_MAX_HACC_M  5.0f
/* Erdfeld in der Schweiz ca. 0.48 G. Ausserhalb: Kompass gestoert oder nicht kalibriert */
#define NAV_FIELD_MIN_G      0.35f
#define NAV_FIELD_MAX_G      0.65f

typedef struct {
    float mag_offset[3];      /* Gauss, aus "magcal" */
    float mag_align;          /* 0..3 = 0/90/180/270 Grad, 4..7 = gleich, aber Modul auf dem Kopf */
    float mag_declination;    /* Grad, Osten positiv */
} nav_config_t;

typedef struct {
    gps_fix_t gps;
    uint32_t  gps_ms, mag_ms, baro_ms;       /* Zeit des letzten Werts, 0 = noch nie */
    bool      gps_ok;                        /* aktuelle, brauchbare 3D-Position */
    bool      mag_ok, baro_ok;

    float     mag_body[3];                   /* ausgerichtet und korrigiert (x vorne, y links, z oben) */
    float     heading_deg;                   /* Richtung der Nase, geografisch */

    uint32_t  baro_count;                    /* zaehlt mit jedem neuen Wert */
    float     pressure_pa, baro_temp_c;
    float     ground_pa;                     /* Bodendruck, disarmed laufend nachgefuehrt */
    float     baro_alt_m;                    /* Hoehe ueber dem Startpunkt */

    bool      was_armed;
    bool      home_ok;                       /* beim Armen war die Position gut genug */
    int32_t   home_lat_e7, home_lon_e7;
    float     home_dist_m, home_bearing_deg; /* Weg zurueck zum Startpunkt */
} nav_t;

void nav_init(nav_t *n);
void nav_on_gps(nav_t *n, const gps_fix_t *fix, uint32_t now_ms);
/* mag_gauss: Rohwerte in den Achsen des Sensors */
void nav_on_mag(nav_t *n, const nav_config_t *c, const float mag_gauss[3],
                float roll_deg, float pitch_deg, uint32_t now_ms);
void nav_on_baro(nav_t *n, float pressure_pa, float temp_c, bool armed, uint32_t now_ms);
/* regelmaessig aufrufen: Timeouts, Startpunkt beim Armen, Distanz */
void nav_update(nav_t *n, bool armed, uint32_t now_ms);

/* Distanz [m] und Richtung [Grad] von a nach b (ebene Naeherung, gut bis einige km) */
void nav_distance_bearing(int32_t lat_a, int32_t lon_a, int32_t lat_b, int32_t lon_b,
                          float *dist_m, float *bearing_deg);
/* Einbaurichtung bestimmen: Drohne waagrecht, Nase nach Norden, Offset schon kalibriert.
 * Rueckgabe mag_align 0..7, -1 = nicht eindeutig (mehr als 30 Grad daneben oder Feld gestoert).
 * error_deg: restliche Abweichung von Norden */
int  nav_find_align(const float mag_gauss[3], const float offset[3], float *error_deg);
/* Sensorachsen -> Koerpersystem */
void nav_align_mag(int align, const float in[3], float out[3]);
