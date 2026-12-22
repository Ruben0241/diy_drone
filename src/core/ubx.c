#include "ubx.h"
#include <string.h>

enum { S_SYNC1, S_SYNC2, S_CLASS, S_ID, S_LEN1, S_LEN2, S_PAYLOAD, S_CK_A, S_CK_B };

static uint32_t u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static int32_t i32(const uint8_t *p) { return (int32_t)u32(p); }

void ubx_parser_init(ubx_parser_t *p) { memset(p, 0, sizeof(*p)); }

static void decode_pvt(const uint8_t *b, gps_fix_t *f)
{
    f->itow_ms = u32(&b[0]);
    f->fix_type = b[20];
    f->fix_ok = (b[21] & 0x01u) != 0;
    f->sats = b[23];
    f->lon_e7 = i32(&b[24]);
    f->lat_e7 = i32(&b[28]);
    f->alt_msl_m = (float)i32(&b[36]) * 1e-3f;
    f->h_acc_m = (float)u32(&b[40]) * 1e-3f;
    f->v_acc_m = (float)u32(&b[44]) * 1e-3f;
    for (int k = 0; k < 3; k++) f->vel_ned[k] = (float)i32(&b[48 + 4 * k]) * 1e-3f;
    f->speed_mps = (float)i32(&b[60]) * 1e-3f;
    f->course_deg = (float)i32(&b[64]) * 1e-5f;
}

static void checksum(ubx_parser_t *p, uint8_t b)
{
    p->ck_a = (uint8_t)(p->ck_a + b);
    p->ck_b = (uint8_t)(p->ck_b + p->ck_a);
}

bool ubx_parser_feed(ubx_parser_t *p, uint8_t b, gps_fix_t *fix)
{
    switch (p->state) {
    case S_SYNC1:
        if (b == 0xB5u) p->state = S_SYNC2;
        break;
    case S_SYNC2:
        p->state = (b == 0x62u) ? S_CLASS : (b == 0xB5u) ? S_SYNC2 : S_SYNC1;
        p->ck_a = p->ck_b = 0;
        break;
    case S_CLASS: p->cls = b; checksum(p, b); p->state = S_ID; break;
    case S_ID:    p->id = b;  checksum(p, b); p->state = S_LEN1; break;
    case S_LEN1:  p->len = b; checksum(p, b); p->state = S_LEN2; break;
    case S_LEN2:
        p->len = (uint16_t)(p->len | ((uint16_t)b << 8));
        checksum(p, b);
        p->pos = 0;
        if (p->len > 1024u) p->state = S_SYNC1;          /* unplausibel: neu suchen */
        else p->state = p->len ? S_PAYLOAD : S_CK_A;
        break;
    case S_PAYLOAD:
        if (p->pos < UBX_PAYLOAD_MAX) p->payload[p->pos] = b;
        checksum(p, b);
        if (++p->pos >= p->len) p->state = S_CK_A;
        break;
    case S_CK_A:
        p->state = (b == p->ck_a) ? S_CK_B : S_SYNC1;
        if (b != p->ck_a) p->crc_errors++;
        break;
    default: /* S_CK_B */
        p->state = S_SYNC1;
        if (b != p->ck_b) { p->crc_errors++; break; }
        p->frames_ok++;
        if (p->cls == 0x01u && p->id == 0x07u && p->len == 92u) {
            decode_pvt(p->payload, fix);
            return true;
        }
        break;
    }
    return false;
}

/* ---------- Einstellen (Schluessel aus der u-blox M10 Interface Description) ---------- */

static uint32_t put_key(uint8_t *b, uint32_t n, uint32_t key, uint32_t value, uint32_t size)
{
    for (uint32_t k = 0; k < 4; k++) b[n++] = (uint8_t)(key >> (8u * k));
    for (uint32_t k = 0; k < size; k++) b[n++] = (uint8_t)(value >> (8u * k));
    return n;
}

uint32_t ubx_build_config(uint8_t out[UBX_CONFIG_MAX])
{
    uint32_t n = 0;
    out[n++] = 0xB5; out[n++] = 0x62;
    out[n++] = 0x06; out[n++] = 0x8A;                    /* CFG-VALSET */
    out[n++] = 0; out[n++] = 0;                          /* Laenge, unten */
    out[n++] = 0; out[n++] = 0x01;                       /* Version 0, Ebene RAM */
    out[n++] = 0; out[n++] = 0;
    n = put_key(out, n, 0x40520001u, 115200u, 4);        /* CFG-UART1-BAUDRATE */
    n = put_key(out, n, 0x10740001u, 1u, 1);             /* CFG-UART1OUTPROT-UBX */
    n = put_key(out, n, 0x10740002u, 0u, 1);             /* CFG-UART1OUTPROT-NMEA aus */
    n = put_key(out, n, 0x20910007u, 1u, 1);             /* CFG-MSGOUT-UBX_NAV_PVT_UART1 */
    n = put_key(out, n, 0x30210001u, 100u, 2);           /* CFG-RATE-MEAS 100 ms */
    n = put_key(out, n, 0x20110021u, 6u, 1);             /* CFG-NAVSPG-DYNMODEL: AIR1 */
    const uint32_t len = n - 6u;
    out[4] = (uint8_t)len; out[5] = (uint8_t)(len >> 8);
    uint8_t a = 0, b = 0;
    for (uint32_t k = 2; k < n; k++) { a = (uint8_t)(a + out[k]); b = (uint8_t)(b + a); }
    out[n++] = a; out[n++] = b;
    return n;
}
