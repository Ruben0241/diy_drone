#include "navsensors.h"
#include "bmp280_calc.h"
#include "dps310_calc.h"
#include "mag_calc.h"

/* ---------- Kompass ---------- */

static mag_type_t mag_type;
static i2c_bus_t  mag_bus;
static uint8_t    mag_addr;
static uint8_t    ist_wait;            /* Abfragen seit dem Start der Messung (IST8310) */

static bool mwr(uint8_t reg, uint8_t v) { return i2c_write_reg(mag_bus, mag_addr, reg, v); }
static bool mrd(uint8_t reg, uint8_t *b, uint8_t n) { return i2c_read_regs(mag_bus, mag_addr, reg, b, n); }
static bool mag_id(uint8_t addr, uint8_t reg, uint8_t want)
{
    uint8_t id = 0;
    mag_addr = addr;
    return mrd(reg, &id, 1) && id == want;
}

bool mag_init(i2c_bus_t bus, void (*wait_ms)(uint32_t))
{
    mag_bus = bus;
    mag_type = MAG_NONE;
    if (mag_id(0x0D, 0x0D, 0xFF)) {
        if (mwr(0x0A, 0x80) &&                          /* Reset */
            mwr(0x0B, 0x01) &&                          /* SET/RESET-Periode laut Datenblatt */
            mwr(0x09, 0x15)) mag_type = MAG_QMC5883L;   /* dauernd, 50 Hz, +-8 G, OSR 512 */
    } else if (mag_id(0x2C, 0x00, 0x80)) {
        if (mwr(0x29, 0x06) &&                          /* Vorzeichen der Achsen laut Datenblatt */
            mwr(0x0B, 0x08) &&                          /* +-8 G, SET/RESET ein */
            mwr(0x0A, 0x17)) mag_type = MAG_QMC5883P;   /* dauernd, 50 Hz, OSR1 4 */
    } else {
        /* Adresse je nach Beschaltung 0x0C bis 0x0F, ueblich 0x0E */
        for (uint8_t a = 0x0C; a <= 0x0F && mag_type == MAG_NONE; a++) {
            if (!mag_id(a, 0x00, 0x10)) continue;
            if (!mwr(0x0B, 0x01)) continue;             /* Reset */
            wait_ms(20);
            if (mwr(0x41, 0x24) &&                      /* 16-fach mitteln */
                mwr(0x42, 0xC0) &&                      /* Pulsdauer laut Datenblatt */
                mwr(0x0A, 0x01)) mag_type = MAG_IST8310;   /* erste Einzelmessung */
            ist_wait = 0;
        }
    }
    if (mag_type == MAG_NONE) mag_addr = 0;
    return mag_type != MAG_NONE;
}

static bool ist8310_read(float gauss[3])
{
    uint8_t st = 0, b[6];
    if (!mrd(0x02, &st, 1) || !(st & 0x01u)) {
        if (++ist_wait >= 10u) { ist_wait = 0; (void)mwr(0x0A, 0x01); }   /* Start verloren: neu ausloesen */
        return false;
    }
    const bool ok = mrd(0x03, b, 6);
    ist_wait = 0;
    (void)mwr(0x0A, 0x01);                              /* naechste Einzelmessung */
    if (ok) mag_convert(MAG_IST8310, b, gauss);
    return ok;
}

bool mag_read(float gauss[3])
{
    if (mag_type == MAG_NONE) return false;
    if (mag_type == MAG_IST8310) return ist8310_read(gauss);
    const bool l = mag_type == MAG_QMC5883L;
    uint8_t st, b[6];
    if (!mrd(l ? 0x06 : 0x09, &st, 1) || !(st & 0x01u)) return false;
    if (!mrd(l ? 0x00 : 0x01, b, 6)) return false;
    if (st & 0x02u) return false;                       /* Ueberlauf: Werte unbrauchbar */
    mag_convert(mag_type, b, gauss);
    return true;
}

uint8_t mag_address(void) { return mag_addr; }
const char *mag_name(void)
{
    return mag_type == MAG_QMC5883L ? "QMC5883L" : mag_type == MAG_QMC5883P ? "QMC5883P" :
           mag_type == MAG_IST8310 ? "IST8310" : "";
}

/* ---------- DPS310 ---------- */

static uint8_t dps_addr;
static dps310_coef_t coef;

static bool wr(uint8_t reg, uint8_t v) { return i2c_write_reg(I2C_BUS_1, dps_addr, reg, v); }
static bool rd(uint8_t reg, uint8_t *b, uint8_t n) { return i2c_read_regs(I2C_BUS_1, dps_addr, reg, b, n); }

static bool dps310_init(void (*wait_ms)(uint32_t))
{
    static const uint8_t addrs[2] = { 0x76, 0x77 };
    dps_addr = 0;
    for (int k = 0; k < 2; k++) {
        uint8_t id = 0;
        if (i2c_read_regs(I2C_BUS_1, addrs[k], 0x0D, &id, 1) && id == 0x10u) { dps_addr = addrs[k]; break; }
    }
    if (!dps_addr) return false;

    bool ok = wr(0x0C, 0x09);                           /* Reset */
    wait_ms(50);
    uint8_t st = 0;
    for (int k = 0; k < 5 && ok; k++) {                 /* Koeffizienten und Sensor bereit */
        if (rd(0x08, &st, 1) && (st & 0xC0u) == 0xC0u) break;
        wait_ms(10);
    }
    uint8_t c[DPS310_COEF_LEN], src = 0;
    ok = ok && (st & 0xC0u) == 0xC0u && rd(0x10, c, 9) && rd(0x19, &c[9], 9) && rd(0x28, &src, 1);
    if (ok) {
        dps310_parse_coef(c, &coef);
        /* Korrektur der Temperaturmessung (Infineon-Bibliothek, Linux-Treiber) */
        ok = wr(0x0E, 0xA5) && wr(0x0F, 0x96) && wr(0x62, 0x02) && wr(0x0E, 0x00) && wr(0x0F, 0x00) &&
             wr(0x06, 0x44) &&                          /* Druck 16/s, 16-fach */
             wr(0x07, (uint8_t)(0x44u | (src & 0x80u))) &&  /* Temperatur gleich, Quelle wie kalibriert */
             wr(0x09, 0x0C) &&                          /* Ergebnis-Shift, noetig ab 16-fach */
             wr(0x08, 0x07);                            /* dauernd messen */
    }
    if (!ok) dps_addr = 0;
    return ok;
}

static bool dps310_read(float *pressure_pa, float *temp_c)
{
    uint8_t st, r[6];
    if (!dps_addr || !rd(0x08, &st, 1) || !(st & 0x10u)) return false;   /* PRS_RDY */
    if (!rd(0x00, r, 6)) return false;
    dps310_compensate(&coef, r, pressure_pa, temp_c);
    return true;
}

/* ---------- BMP280 ---------- */

#define BMP_OSRS     0x33u       /* Temperatur 1-fach, Druck 8-fach, dauernd messen */
#define BMP_CONFIG   0x04u       /* Pause 0.5 ms, Filter 2 */

static uint8_t bmp_addr;
static bmp280_calib_t bmp_cal;
static uint8_t bmp_last[6];

static bool bmp280_init(void (*wait_ms)(uint32_t))
{
    bmp_addr = 0;
    for (uint8_t a = 0x76; a <= 0x77; a++) {
        uint8_t id = 0, c[BMP280_CALIB_LEN];
        if (!i2c_read_regs(I2C_BUS_1, a, 0xD0, &id, 1) || id != 0x58u) continue;
        if (!i2c_write_reg(I2C_BUS_1, a, 0xE0, 0xB6)) continue;   /* Reset */
        wait_ms(10);
        /* in zwei Teilen: gleich kurze Zugriffe wie beim DPS310 */
        if (!i2c_read_regs(I2C_BUS_1, a, 0x88, c, 12) || !i2c_read_regs(I2C_BUS_1, a, 0x94, &c[12], 12)) continue;
        bmp280_parse_calib(c, &bmp_cal);
        if (bmp_cal.t1 == 0u || bmp_cal.p1 == 0u) continue;
        if (!i2c_write_reg(I2C_BUS_1, a, 0xF5, BMP_CONFIG) || !i2c_write_reg(I2C_BUS_1, a, 0xF4, BMP_OSRS)) continue;
        bmp_addr = a;
        return true;
    }
    return false;
}

static bool bmp280_read(float *pressure_pa, float *temp_c)
{
    uint8_t r[6];
    if (!i2c_read_regs(I2C_BUS_1, bmp_addr, 0xF7, r, 6)) return false;
    /* kein "Messung fertig"-Bit: neu ist, was sich geaendert hat. 0x80000 = noch keine Messung */
    bool same = true;
    for (int k = 0; k < 6; k++) { same = same && r[k] == bmp_last[k]; bmp_last[k] = r[k]; }
    if (same || (r[0] == 0x80u && r[1] == 0u)) return false;
    bmp280_compensate(&bmp_cal, r, pressure_pa, temp_c);
    return true;
}

/* ---------- gemeinsamer Zugriff ---------- */

bool baro_init(void (*wait_ms)(uint32_t))
{
    bmp_addr = 0;
    return dps310_init(wait_ms) || bmp280_init(wait_ms);
}

bool baro_read(float *pressure_pa, float *temp_c)
{
    if (dps_addr) return dps310_read(pressure_pa, temp_c);
    if (bmp_addr) return bmp280_read(pressure_pa, temp_c);
    return false;
}

uint8_t baro_address(void) { return dps_addr ? dps_addr : bmp_addr; }
const char *baro_name(void) { return dps_addr ? "DPS310" : bmp_addr ? "BMP280" : ""; }
