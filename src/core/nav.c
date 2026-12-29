#include "nav.h"
#include "dps310_calc.h"
#include "util.h"
#include <math.h>
#include <string.h>

static float wrap360(float a)
{
    a = fmodf(a, 360.0f);
    return a < 0.0f ? a + 360.0f : a;
}

void nav_init(nav_t *n) { memset(n, 0, sizeof(*n)); }

void nav_distance_bearing(int32_t lat_a, int32_t lon_a, int32_t lat_b, int32_t lon_b,
                          float *dist_m, float *bearing_deg)
{
    /* Differenzen zuerst ganzzahlig bilden: float hat fuer absolute Koordinaten zu wenig Stellen */
    const float m_per_e7 = 0.0111319491f;              /* 6378137 m * pi/180 * 1e-7 */
    int64_t dlon = (int64_t)lon_b - lon_a;
    if (dlon > 1800000000LL) dlon -= 3600000000LL;
    if (dlon < -1800000000LL) dlon += 3600000000LL;
    const float lat_mid = ((float)lat_a * 0.5f + (float)lat_b * 0.5f) * 1e-7f * DEG2RAD;
    const float north = (float)((int64_t)lat_b - lat_a) * m_per_e7;
    const float east = (float)dlon * m_per_e7 * cosf(lat_mid);
    *dist_m = sqrtf(north * north + east * east);
    *bearing_deg = (*dist_m > 0.01f) ? wrap360(atan2f(east, north) * RAD2DEG) : 0.0f;
}

void nav_align_mag(int align, const float in[3], float out[3])
{
    float x = in[0], y = in[1], z = in[2];
    if (align >= 4) { y = -y; z = -z; align -= 4; }    /* 180 Grad um x: Modul auf dem Kopf */
    switch (align) {                                   /* danach Drehung um z */
    case 1:  out[0] = -y; out[1] = x;  break;
    case 2:  out[0] = -x; out[1] = -y; break;
    case 3:  out[0] = y;  out[1] = -x; break;
    default: out[0] = x;  out[1] = y;  break;
    }
    out[2] = z;
}

int nav_find_align(const float mag_gauss[3], const float offset[3], float *error_deg)
{
    float s[3], b[3], best = 360.0f;
    int found = -1;
    for (int k = 0; k < 3; k++) s[k] = mag_gauss[k] - offset[k];
    const float field = sqrtf(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]);
    *error_deg = 0.0f;
    if (field < NAV_FIELD_MIN_G || field > NAV_FIELD_MAX_G) return -1;
    for (int al = 0; al < 8; al++) {
        nav_align_mag(al, s, b);
        if (b[2] > -0.5f * field) continue;            /* auf der Nordhalbkugel zeigt das Feld nach unten */
        const float e = atan2f(b[1], b[0]) * RAD2DEG;
        if (fabsf(e) < fabsf(best)) { best = e; found = al; }
    }
    if (found >= 0) *error_deg = best;
    return fabsf(best) <= 30.0f ? found : -1;
}

void nav_on_gps(nav_t *n, const gps_fix_t *fix, uint32_t now_ms)
{
    n->gps = *fix;
    n->gps_ms = now_ms ? now_ms : 1u;
}

void nav_on_mag(nav_t *n, const nav_config_t *c, const float mag_gauss[3],
                float roll_deg, float pitch_deg, uint32_t now_ms)
{
    float s[3];
    for (int k = 0; k < 3; k++) s[k] = mag_gauss[k] - c->mag_offset[k];
    nav_align_mag((int)c->mag_align, s, n->mag_body);
    n->mag_ms = now_ms ? now_ms : 1u;

    /* Neigung herausrechnen: Koerpersystem -> waagrechtes System (Ry * Rx, wie mahony.h) */
    const float r = roll_deg * DEG2RAD, p = pitch_deg * DEG2RAD;
    const float *m = n->mag_body;
    const float y1 = m[1] * cosf(r) - m[2] * sinf(r);
    const float z1 = m[1] * sinf(r) + m[2] * cosf(r);
    const float x2 = m[0] * cosf(p) + z1 * sinf(p);
    /* Nase nach Osten -> Norden liegt links (+y) */
    n->heading_deg = wrap360(atan2f(y1, x2) * RAD2DEG + c->mag_declination);
}

void nav_on_baro(nav_t *n, float pressure_pa, float temp_c, bool armed, uint32_t now_ms)
{
    if (!(pressure_pa > 30000.0f && pressure_pa < 120000.0f)) return;   /* Messbereich, auch NaN */
    n->pressure_pa = pressure_pa;
    n->baro_temp_c = temp_c;
    n->baro_ms = now_ms ? now_ms : 1u;
    if (!armed) {
        /* Wetter und Erwaermung am Boden nachfuehren, beim Armen einfrieren */
        n->ground_pa = (n->ground_pa <= 0.0f) ? pressure_pa
                                              : n->ground_pa + 0.05f * (pressure_pa - n->ground_pa);
    }
    /* erster Wert erst im Flug: kein Bezug -> diesen Wert nehmen */
    if (n->ground_pa <= 0.0f) n->ground_pa = pressure_pa;
    n->baro_alt_m = baro_altitude_m(pressure_pa, n->ground_pa);
    if (++n->baro_count == 0u) n->baro_count = 1u;
}

static bool fresh(uint32_t t, uint32_t now, uint32_t timeout) { return t != 0u && now - t < timeout; }

void nav_update(nav_t *n, bool armed, uint32_t now_ms)
{
    n->gps_ok = fresh(n->gps_ms, now_ms, NAV_GPS_TIMEOUT_MS) && n->gps.fix_ok && n->gps.fix_type == 3u;
    n->mag_ok = fresh(n->mag_ms, now_ms, NAV_MAG_TIMEOUT_MS);
    n->baro_ok = fresh(n->baro_ms, now_ms, NAV_BARO_TIMEOUT_MS);

    if (armed && !n->was_armed) {
        /* Startpunkt nur genau beim Armen setzen. War die Position schlecht, gibt es fuer
         * diesen Flug keinen: ein spaeterer Punkt waere irgendwo in der Luft. */
        n->home_ok = n->gps_ok && n->gps.sats >= NAV_HOME_MIN_SATS && n->gps.h_acc_m <= NAV_HOME_MAX_HACC_M;
        if (n->home_ok) {
            n->home_lat_e7 = n->gps.lat_e7;
            n->home_lon_e7 = n->gps.lon_e7;
        }
        n->home_dist_m = n->home_bearing_deg = 0.0f;
    }
    n->was_armed = armed;
    if (n->home_ok && n->gps_ok) {
        nav_distance_bearing(n->gps.lat_e7, n->gps.lon_e7, n->home_lat_e7, n->home_lon_e7,
                             &n->home_dist_m, &n->home_bearing_deg);
    }
}
