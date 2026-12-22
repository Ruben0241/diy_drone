/*
 * ubx.h - u-blox-Protokoll (UBX) fuer das GPS-Modul GEP-M10-DQ (u-blox M10)
 *
 * Paketaufbau:
 *   [0xB5][0x62][Klasse][ID][Laenge LE16][Nutzdaten ...][CK_A][CK_B]
 *   Pruefsumme (Fletcher-8) ueber Klasse bis Ende der Nutzdaten
 *
 * Gelesen wird nur NAV-PVT (0x01 0x07, 92 Byte): Position, Geschwindigkeit, Genauigkeit.
 * NMEA-Text und andere Pakete werden uebersprungen.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define UBX_PAYLOAD_MAX 92u

typedef struct {
    uint32_t itow_ms;           /* Zeit in der GPS-Woche */
    uint8_t  fix_type;          /* 0 kein, 2 = 2D, 3 = 3D */
    bool     fix_ok;            /* gnssFixOK: innerhalb der Genauigkeitsgrenzen */
    uint8_t  sats;
    int32_t  lat_e7, lon_e7;    /* Grad * 1e7 */
    float    alt_msl_m;
    float    h_acc_m, v_acc_m;  /* geschaetzte Genauigkeit */
    float    vel_ned[3];        /* m/s: Nord, Ost, unten */
    float    speed_mps;         /* ueber Grund */
    float    course_deg;        /* Bewegungsrichtung ueber Grund, 0 = Nord */
} gps_fix_t;

typedef struct {
    uint8_t  state;
    uint8_t  cls, id;
    uint16_t len, pos;
    uint8_t  ck_a, ck_b;
    uint8_t  payload[UBX_PAYLOAD_MAX];
    uint32_t frames_ok, crc_errors;
} ubx_parser_t;

void ubx_parser_init(ubx_parser_t *p);
/* Ein Byte einspeisen. true = neue Position in *fix */
bool ubx_parser_feed(ubx_parser_t *p, uint8_t byte, gps_fix_t *fix);

/* Einstellpaket (CFG-VALSET, nur RAM): 115200 Baud, 10 Hz, nur NAV-PVT, Flugmodell "airborne < 1 g".
 * Rueckgabe: Laenge */
#define UBX_CONFIG_MAX 64u
uint32_t ubx_build_config(uint8_t out[UBX_CONFIG_MAX]);
