#include "logrec.h"
#include "crsf.h"
#include <string.h>

uint8_t logrec_crc8(const uint8_t *data, uint32_t len)
{
    return crsf_crc8(data, len);   /* gleiche CRC8 (Polynom 0xD5) wie CRSF */
}

static void put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

static int32_t round_clamp(float x, int32_t lo, int32_t hi)
{
    const float r = (x >= 0.0f) ? x + 0.5f : x - 0.5f;
    if (r <= (float)lo) return lo;
    if (r >= (float)hi) return hi;
    return (int32_t)r;
}

static void finish(uint8_t out[LOGREC_SIZE])
{
    out[LOGREC_SIZE - 1] = logrec_crc8(out, LOGREC_SIZE - 1);
}

void logrec_encode_data(const logrec_data_t *d, uint8_t out[LOGREC_SIZE])
{
    memset(out, 0, LOGREC_SIZE);
    out[0] = LOGREC_TYPE_DATA;
    out[1] = d->flags;
    put_u32(&out[2], d->t_us);
    for (int a = 0; a < 3; a++) {
        put_u16(&out[6 + 2 * a], (uint16_t)(int16_t)round_clamp(d->setpoint_dps[a] * 10.0f, -32768, 32767));
        put_u16(&out[12 + 2 * a], (uint16_t)(int16_t)round_clamp(d->gyro_dps[a] * 10.0f, -32768, 32767));
    }
    for (int m = 0; m < 4; m++) {
        put_u16(&out[18 + 2 * m], d->motor[m]);
    }
    put_u16(&out[26], (uint16_t)round_clamp(d->throttle * 10000.0f, 0, 10000));
    put_u16(&out[28], (uint16_t)round_clamp(d->vbat_v * 1000.0f, 0, 65535));
    out[30] = d->link_quality;
    finish(out);
}

void logrec_encode_header(const logrec_header_t *h, uint8_t out[LOGREC_SIZE])
{
    memset(out, 0, LOGREC_SIZE);
    out[0] = LOGREC_TYPE_HEADER;
    out[1] = LOGREC_VERSION;
    put_u32(&out[2], h->git_hash);
    put_u16(&out[6], h->loop_hz);
    put_u16(&out[8], h->log_hz);
    for (int a = 0; a < 3; a++) {
        for (int k = 0; k < 3; k++) {
            out[10 + 3 * a + k] = (uint8_t)round_clamp(h->pid[a][k], 0, 255);
        }
    }
    put_u16(&out[19], h->max_rate_dps);
    out[21] = h->gyro_lpf_hz;
    out[22] = h->dterm_lpf_hz;
    for (int a = 0; a < 3; a++) {
        put_u16(&out[23 + 2 * a], (uint16_t)round_clamp(h->ff[a], 0, 65535));
    }
    out[29] = h->flags;
    finish(out);
}

static uint16_t i16(float x) { return (uint16_t)(int16_t)round_clamp(x, -32768, 32767); }

void logrec_encode_nav(const nav_t *n, uint32_t t_us, uint8_t out[LOGREC_SIZE])
{
    memset(out, 0, LOGREC_SIZE);
    out[0] = LOGREC_TYPE_NAV;
    out[1] = (uint8_t)((n->gps_ok ? 1u : 0u) | (n->home_ok ? 2u : 0u) |
                       (n->mag_ok ? 4u : 0u) | (n->baro_ok ? 8u : 0u));
    put_u32(&out[2], t_us);
    put_u32(&out[6], (uint32_t)n->gps.lat_e7);
    put_u32(&out[10], (uint32_t)n->gps.lon_e7);
    put_u16(&out[14], i16(n->gps.alt_msl_m * 10.0f));
    put_u16(&out[16], i16(n->baro_alt_m * 100.0f));
    for (int k = 0; k < 3; k++) put_u16(&out[18 + 2 * k], i16(n->gps.vel_ned[k] * 100.0f));
    put_u16(&out[24], (uint16_t)round_clamp(n->heading_deg * 10.0f, 0, 3600));
    out[26] = n->gps.sats;
    out[27] = (uint8_t)round_clamp(n->gps.h_acc_m * 10.0f, 0, 255);
    put_u16(&out[28], (uint16_t)round_clamp(n->home_dist_m * 10.0f, 0, 65535));
    out[30] = (uint8_t)round_clamp(n->home_bearing_deg * 0.5f, 0, 180);
    finish(out);
}

void logrec_encode_alt(const logrec_alt_t *a, uint8_t out[LOGREC_SIZE])
{
    memset(out, 0, LOGREC_SIZE);
    out[0] = LOGREC_TYPE_ALT;
    out[1] = (uint8_t)((a->mode & 0x7Fu) | (a->valid ? 0x80u : 0u));
    put_u32(&out[2], a->t_us);
    put_u16(&out[6], i16(a->h * 100.0f));
    put_u16(&out[8], i16(a->v * 100.0f));
    put_u16(&out[10], i16(a->v_sp * 100.0f));
    put_u16(&out[12], i16(a->baro * 100.0f));
    put_u16(&out[14], i16(a->acc_bias * 1000.0f));
    put_u16(&out[16], (uint16_t)round_clamp(a->throttle_cmd * 10000.0f, 0, 10000));
    put_u16(&out[18], (uint16_t)round_clamp(a->hover * 10000.0f, 0, 10000));
    put_u16(&out[20], (uint16_t)round_clamp(a->land_s * 1000.0f, 0, 65535));
    put_u16(&out[22], i16(a->acc_up * 100.0f));
    out[24] = (uint8_t)(a->state | 0x80u);
    finish(out);
}

void logrec_encode_pad(uint8_t out[LOGREC_SIZE])
{
    memset(out, 0, LOGREC_SIZE);
    out[0] = LOGREC_TYPE_PAD;
    finish(out);
}

bool logrec_crc_ok(const uint8_t rec[LOGREC_SIZE])
{
    return logrec_crc8(rec, LOGREC_SIZE - 1) == rec[LOGREC_SIZE - 1];
}
