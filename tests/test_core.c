/*
 * test_core.c - Tests der hardwareunabhaengigen Module auf dem PC
 *
 *   cmake -S tests -B build-tests && cmake --build build-tests && ./build-tests/test_core
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "blackbox.h"
#include "crsf.h"
#include "logrec.h"
#include "dshot.h"
#include "dshot_dir.h"
#include "mag_calc.h"
#include "flight.h"
#include "mahony.h"
#include "mixer.h"
#include "params.h"
#include "pid.h"
#include "rates.h"
#include "telemetry.h"
#include "nav.h"
#include "ubx.h"
#include "dps310_calc.h"
#include "bmp280_calc.h"
#include <stdlib.h>

static int failures = 0;
static int checks = 0;

#define CHECK(cond) do { checks++; if (!(cond)) { failures++; \
    printf("  FEHLER %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)
#define CHECK_NEAR(a, b, tol) do { checks++; if (fabs((double)(a) - (double)(b)) > (tol)) { failures++; \
    printf("  FEHLER %s:%d: %s = %g, erwartet %g\n", __FILE__, __LINE__, #a, (double)(a), (double)(b)); } } while (0)

/* ---------- CRSF ---------- */

static void test_crsf(void)
{
    printf("CRSF\n");
    /* Beispielpaket aus dem CRSF-Wiki: alle 16 Kanaele = 992 (1500 us) */
    const uint8_t frame[] = {
        0xC8, 0x18, 0x16, 0xE0, 0x03, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C,
        0xE0, 0x03, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C, 0xAD };

    CHECK(crsf_crc8(&frame[2], sizeof(frame) - 3) == 0xAD);

    crsf_parser_t p;
    crsf_parser_init(&p);
    uint16_t ch[CRSF_NUM_CHANNELS] = {0};
    crsf_result_t r = CRSF_NONE;

    /* Muell davor darf nicht stoeren */
    const uint8_t junk[] = { 0x00, 0x13, 0x77 };
    for (unsigned i = 0; i < sizeof(junk); i++) crsf_parser_feed(&p, junk[i], ch, NULL);

    for (unsigned i = 0; i < sizeof(frame); i++) {
        r = crsf_parser_feed(&p, frame[i], ch, NULL);
    }
    CHECK(r == CRSF_RC_CHANNELS);
    for (int i = 0; i < 16; i++) CHECK(ch[i] == 992);

    /* Fehlerhafte Pruefsumme wird verworfen */
    uint8_t bad[sizeof(frame)];
    memcpy(bad, frame, sizeof(frame));
    bad[5] ^= 0x01;
    for (unsigned i = 0; i < sizeof(bad); i++) r = crsf_parser_feed(&p, bad[i], ch, NULL);
    CHECK(r == CRSF_NONE);
    CHECK(p.crc_errors == 1);

    CHECK_NEAR(crsf_to_bipolar(CRSF_CHANNEL_MID), 0.0, 1e-6);
    CHECK_NEAR(crsf_to_bipolar(CRSF_CHANNEL_MAX), 1.0, 2e-3);
    CHECK_NEAR(crsf_to_bipolar(CRSF_CHANNEL_MIN), -1.0, 2e-3);
    CHECK_NEAR(crsf_to_unipolar(CRSF_CHANNEL_MIN), 0.0, 1e-6);
}

/* ---------- DShot ---------- */

static void test_dshot(void)
{
    printf("DShot\n");
    /* Gas 0, ohne Telemetrie: v = 0 -> CRC 0 -> Frame 0 */
    CHECK(dshot_make_frame(0, false) == 0x0000);
    /* Gas 1046 (0b10000010110), keine Telemetrie:
       v = 0x82C, CRC = (0x82C ^ 0x82 ^ 0x8) & 0xF = 0x6 -> Frame 0x82C6 */
    CHECK(dshot_make_frame(1046, false) == 0x82C6);
    /* CRC-Eigenschaft: XOR aller vier Nibbles ist 0 */
    for (uint16_t v = 48; v < 2048; v += 37) {
        const uint16_t fr = dshot_make_frame(v, (v & 1) != 0);
        CHECK(((fr ^ (fr >> 4) ^ (fr >> 8) ^ (fr >> 12)) & 0xF) == 0);
        CHECK((fr >> 5) == v);
    }
    CHECK(dshot_from_output(0.0f, 0.0f) == 48);
    CHECK(dshot_from_output(1.0f, 0.0f) == 2047);
    CHECK(dshot_from_output(0.0f, 0.055f) > 48);

    uint32_t buf[DSHOT_BUFFER_SLOTS * 4];
    memset(buf, 0xFF, sizeof(buf));
    dshot_fill_buffer(&buf[1], 4, 0x8001, 10, 20);
    CHECK(buf[1] == 20);              /* erstes Bit = MSB = 1 */
    CHECK(buf[1 + 4] == 10);
    CHECK(buf[1 + 15 * 4] == 20);     /* letztes Bit = 1 */
    CHECK(buf[1 + 16 * 4] == 0);      /* Abschluss */
    CHECK(buf[0] == 0xFFFFFFFFu);     /* andere Motoren unberuehrt */
}

/* ---------- PID ---------- */

static pid_params_t pid_prm(float p, float i, float d, float f)
{
    pid_params_t prm = {
        .p_gain = p, .i_gain = i, .d_gain = d, .f_gain = f,
        .i_limit = 400, .sum_limit = 500, .dt = 0.001f,
        .dterm_lpf1_type = FILTER_OFF, .dterm_lpf2_type = FILTER_OFF,
        .ff_lpf_hz = 0, .iterm_relax = false, .iterm_relax_hz = 15,
    };
    return prm;
}

static const pid_runtime_t RT_NORMAL = { .i_factor = 1.0f, .d_factor = 1.0f, .stabilise = true };

static void test_pid(void)
{
    {   /* ungueltiger Messwert: Ausgang 0, I bleibt endlich */
        pid_params_t q = { .p_gain = 45, .i_gain = 80, .d_gain = 30, .i_limit = 400, .sum_limit = 500,
                           .dt = 0.001f };
        pid_axis_t a;
        pid_runtime_t r = { .i_factor = 1, .d_factor = 1, .stabilise = true };
        pid_init(&a, &q);
        pid_update(&a, 100, 0, &r);
        CHECK(pid_update(&a, 100, NAN, &r) == 0.0f);
        CHECK(isfinite(a.i_term));
        pid_update(&a, 100, 0, &r);
        CHECK(isfinite(a.d) && a.out > 0.0f);   /* erholt sich wieder (Filter zurueckgesetzt) */
    }

    printf("PID\n");
    pid_axis_t pid;
    pid_params_t prm = pid_prm(45, 0, 0, 0);
    pid_init(&pid, &prm);
    /* nur P: 100 dps Fehler -> 45 * 0.032029 * 100 */
    CHECK_NEAR(pid_update(&pid, 100, 0, &RT_NORMAL), 45 * PID_PTERM_SCALE * 100, 1e-3);

    prm = pid_prm(0, 80, 0, 0);
    pid_init(&pid, &prm);
    for (int i = 0; i < 1000; i++) pid_update(&pid, 10, 0, &RT_NORMAL);
    /* 1 s bei 10 dps: I = 80 * 0.244381 * 10 * 1 */
    CHECK_NEAR(pid.i_term, 80 * PID_ITERM_SCALE * 10, 0.5);

    /* I bleibt begrenzt */
    for (int i = 0; i < 100000; i++) pid_update(&pid, 500, 0, &RT_NORMAL);
    CHECK_NEAR(pid.i_term, 400, 1e-3);

    /* Anti-Windup ueber i_factor: I waechst nicht weiter */
    pid_reset(&pid);
    pid_runtime_t rt = RT_NORMAL;
    rt.i_factor = 0.0f;
    for (int i = 0; i < 1000; i++) pid_update(&pid, 50, 0, &rt);
    CHECK_NEAR(pid.i_term, 0, 1e-6);

    /* stabilise = false: Ausgang 0, I zurueckgesetzt */
    for (int i = 0; i < 100; i++) pid_update(&pid, 50, 0, &RT_NORMAL);
    CHECK(pid.i_term > 0.0f);
    rt = RT_NORMAL; rt.stabilise = false;
    CHECK_NEAR(pid_update(&pid, 50, 0, &rt), 0, 1e-9);
    CHECK_NEAR(pid.i_term, 0, 1e-9);

    /* D auf den Istwert: steigender Istwert -> negativer D-Anteil, Sollsprung -> kein D */
    prm = pid_prm(0, 0, 30, 0);
    pid_init(&pid, &prm);
    pid_update(&pid, 0, 0, &RT_NORMAL);
    float out = 0;
    for (int i = 1; i < 50; i++) out = pid_update(&pid, 0, (float)i, &RT_NORMAL);
    CHECK(out < 0.0f);
    pid_reset(&pid);
    pid_update(&pid, 0, 0, &RT_NORMAL);
    CHECK_NEAR(pid_update(&pid, 300, 0, &RT_NORMAL), 0, 1e-6);
    /* D = Kd * 1 dps/ms = 30 * 0.000529 * 1000; TPA halbiert */
    pid_reset(&pid);
    pid_update(&pid, 0, 0, &RT_NORMAL);
    CHECK_NEAR(pid_update(&pid, 0, -1, &RT_NORMAL), 30 * PID_DTERM_SCALE * 1000, 1e-3);
    rt = RT_NORMAL; rt.d_factor = 0.5f;
    CHECK_NEAR(pid_update(&pid, 0, -2, &rt), 0.5 * 30 * PID_DTERM_SCALE * 1000, 1e-3);

    /* Feedforward: Rampe 0.1 dps/ms -> F = Kf * 100 dps/s */
    prm = pid_prm(0, 0, 0, 100);
    pid_init(&pid, &prm);
    for (int i = 0; i < 20; i++) out = pid_update(&pid, 0.1f * (float)i, 0.1f * (float)i, &RT_NORMAL);
    CHECK_NEAR(out, 100 * PID_FEEDFORWARD_SCALE * 100, 1e-2);

    /* I-Term-Relax: bei schnellem Sollsprung baut sich kaum I auf */
    pid_params_t a = pid_prm(0, 80, 0, 0), b = a;
    b.iterm_relax = true;
    pid_axis_t pa, pb;
    pid_init(&pa, &a); pid_init(&pb, &b);
    for (int i = 0; i < 30; i++) { pid_update(&pa, 400, 0, &RT_NORMAL); pid_update(&pb, 400, 0, &RT_NORMAL); }
    CHECK(pb.i_term < 0.2f * pa.i_term);
    /* im Dauerzustand wirkt I wieder normal */
    for (int i = 0; i < 2000; i++) { pid_update(&pb, 10, 0, &RT_NORMAL); }
    CHECK(pb.i_term > 30.0f);

    /* Begrenzung der Summe; sum_raw behaelt den echten Wert */
    prm = pid_prm(200, 0, 0, 0);
    pid_init(&pid, &prm);
    CHECK_NEAR(pid_update(&pid, 1000, 0, &RT_NORMAL), 500, 1e-3);
    CHECK(pid.sum_raw > 500.0f);
}

/* ---------- Filter und Rates ---------- */

static float sine_gain(void (*init)(biquad_t *, float, float, float), float fc, float q, float f_test)
{
    biquad_t bq;
    init(&bq, fc, 1000.0f, q);
    float peak = 0;
    for (int i = 0; i < 4000; i++) {
        const float y = biquad_apply(&bq, sinf(2.0f * 3.14159265f * f_test * (float)i / 1000.0f));
        if (i > 3000 && fabsf(y) > peak) peak = fabsf(y);
    }
    return peak;
}

static void test_filters_rates(void)
{
    printf("Filter und Rates\n");
    /* Butterworth-Tiefpass 100 Hz: bei 100 Hz -3 dB (0.707), bei 10 Hz ~1, bei 400 Hz klein */
    CHECK_NEAR(sine_gain(biquad_init_lpf, 100, 0.7071f, 100), 0.707, 0.02);
    CHECK_NEAR(sine_gain(biquad_init_lpf, 100, 0.7071f, 10), 1.0, 0.01);
    CHECK(sine_gain(biquad_init_lpf, 100, 0.7071f, 400) < 0.08f);
    /* Notch 200 Hz: bei 200 Hz fast 0, weit weg ~1 */
    const float q = notch_q_from_cutoff(200, 160);
    CHECK_NEAR(q, 200.0 * 160.0 / (200.0 * 200.0 - 160.0 * 160.0), 1e-4);
    CHECK(sine_gain(biquad_init_notch, 200, q, 200) < 0.02f);
    CHECK_NEAR(sine_gain(biquad_init_notch, 200, q, 20), 1.0, 0.02);
    /* PT1: Gleichanteil wird 1, bei fc Amplitude ~0.707 (nur fuer fc << fs genau) */
    lpf_stage_t st;
    lpf_stage_init(&st, FILTER_PT1, 20, 1000);
    float y = 0;
    for (int i = 0; i < 2000; i++) y = lpf_stage_apply(&st, 1.0f);
    CHECK_NEAR(y, 1.0, 1e-4);
    lpf_stage_init(&st, FILTER_BIQUAD, 600, 1000);   /* ueber Nyquist -> aus */
    CHECK(st.type == FILTER_OFF);

    /* Rates wie Betaflight "Actual": linear bei center = max */
    CHECK_NEAR(rates_apply(0.5f, 400, 400, 0.5f), 200, 1e-3);
    CHECK_NEAR(rates_apply(-1.0f, 400, 400, 0), -400, 1e-3);
    /* Betaflight-Standard (70 / 670, expo 0): Vollausschlag 670, halber Ausschlag 35 + 600*0.25 */
    CHECK_NEAR(rates_apply(1.0f, 70, 670, 0), 670, 1e-3);
    CHECK_NEAR(rates_apply(0.5f, 70, 670, 0), 35 + 600 * 0.25, 1e-3);
    CHECK_NEAR(rates_apply(-0.5f, 70, 670, 0), -(35 + 600 * 0.25), 1e-3);
}

/* ---------- Mischer ---------- */

static void test_mixer(void)
{
    printf("Mischer\n");
    mixer_config_t cfg = { .yaw_motors_reversed = false };
    float m[4];

    mixer_mix(&cfg, 0.5f, 0, 0, 0, m);
    for (int i = 0; i < 4; i++) CHECK_NEAR(m[i], 0.5, 1e-6);

    /* positives Roll (nach rechts rollen) -> linke Motoren (3, 4) staerker */
    mixer_mix(&cfg, 0.5f, 0.1f, 0, 0, m);
    CHECK(m[2] > m[0] && m[3] > m[1]);

    /* positives Pitch (Nase runter) -> hintere Motoren (1, 3) staerker */
    mixer_mix(&cfg, 0.5f, 0, 0.1f, 0, m);
    CHECK(m[0] > m[1] && m[2] > m[3]);

    /* Desaturierung: Regelanteil bleibt erhalten, auch bei Gas 0 */
    mixer_mix(&cfg, 0.0f, 0.2f, 0, 0, m);
    CHECK(m[2] - m[0] > 0.39f);
    for (int i = 0; i < 4; i++) CHECK(m[i] >= 0.0f && m[i] <= 1.0f);

    mixer_mix(&cfg, 1.0f, 0.8f, 0.8f, 0.8f, m);
    for (int i = 0; i < 4; i++) CHECK(m[i] >= 0.0f && m[i] <= 1.0f);
}

/* ---------- Mahony ---------- */

static void test_mahony(void)
{
    printf("Mahony\n");
    mahony_t m;
    float r, p, y;

    /* Stillstand, waagrecht: bleibt bei 0 */
    mahony_init(&m, 0.25f, 0);
    for (int i = 0; i < 2000; i++) mahony_update(&m, 0, 0, 0, 0, 0, 1, true, 0.001f);
    mahony_get_euler_deg(&m, &r, &p, &y);
    CHECK_NEAR(r, 0, 0.01); CHECK_NEAR(p, 0, 0.01);

    /* Rechts um 30 Grad geneigt (y zeigt teilweise nach oben) -> roll = +30 */
    mahony_init(&m, 2.0f, 0);
    for (int i = 0; i < 20000; i++)
        mahony_update(&m, 0, 0, 0, 0, sinf(30 * DEG2RAD), cosf(30 * DEG2RAD), true, 0.001f);
    mahony_get_euler_deg(&m, &r, &p, &y);
    CHECK_NEAR(r, 30, 0.5);

    /* Nase 20 Grad nach unten (x zeigt teilweise nach unten) -> pitch = +20 */
    mahony_init(&m, 2.0f, 0);
    for (int i = 0; i < 20000; i++)
        mahony_update(&m, 0, 0, 0, -sinf(20 * DEG2RAD), 0, cosf(20 * DEG2RAD), true, 0.001f);
    mahony_get_euler_deg(&m, &r, &p, &y);
    CHECK_NEAR(p, 20, 0.5);

    /* Nur Gyro: +90 dps Rollrate fuer 0.5 s -> roll = +45 */
    mahony_init(&m, 0, 0);
    for (int i = 0; i < 500; i++) mahony_update(&m, 90 * DEG2RAD, 0, 0, 0, 0, 1, false, 0.001f);
    mahony_get_euler_deg(&m, &r, &p, &y);
    CHECK_NEAR(r, 45, 0.1);

    /* Nur Gyro: +60 dps Nickrate fuer 0.5 s -> pitch = +30 */
    mahony_init(&m, 0, 0);
    for (int i = 0; i < 500; i++) mahony_update(&m, 0, 60 * DEG2RAD, 0, 0, 0, 1, false, 0.001f);
    mahony_get_euler_deg(&m, &r, &p, &y);
    CHECK_NEAR(p, 30, 0.1);
}

/* ---------- Flugsteuerung: Arming, Failsafe, Regelrichtung ---------- */

static void set_sticks(flight_input_t *in, uint16_t thr, uint16_t arm)
{
    for (int i = 0; i < 16; i++) in->channels[i] = CRSF_CHANNEL_MID;
    in->channels[CH_THROTTLE] = thr;
    in->channels[CH_ARM] = arm;
    in->channels[CH_MODE] = CRSF_CHANNEL_MIN;
}

static void run(flight_t *f, flight_input_t *in, int n)
{
    for (int i = 0; i < n; i++) flight_step(f, in);
}

static void test_flight(void)
{
    printf("Flugsteuerung\n");
    flight_config_t cfg;
    flight_default_config(&cfg);
    flight_t f;
    flight_init(&f, &cfg);

    flight_input_t in;
    memset(&in, 0, sizeof(in));
    in.acc_g[2] = 1.0f;
    in.rc_valid = true;

    /* Arm-Schalter beim Einschalten schon an: darf NICHT armen */
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MAX);
    run(&f, &in, 1500);
    CHECK(f.calibrated);
    CHECK(!f.armed);
    for (int i = 0; i < 4; i++) CHECK(f.dshot[i] == 0);

    /* Schalter aus, wieder ein: armt */
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MIN);
    run(&f, &in, 10);
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MAX);
    run(&f, &in, 10);
    CHECK(f.armed);
    for (int i = 0; i < 4; i++) CHECK(f.dshot[i] >= 48);

    /* Regelrichtung: Drohne rollt nach rechts (positive Rate), Sollwert 0
       -> Regler muss rechte Motoren (1, 2) staerker machen */
    set_sticks(&in, 1200, CRSF_CHANNEL_MAX);
    in.gyro_dps[AXIS_ROLL] = 100.0f;
    run(&f, &in, 20);
    CHECK(f.motor[0] > f.motor[2] && f.motor[1] > f.motor[3]);
    in.gyro_dps[AXIS_ROLL] = 0.0f;

    /* Nase geht nach unten (positive Nickrate) -> vordere Motoren (2, 4) staerker */
    pid_reset(&f.pid[AXIS_PITCH]);
    in.gyro_dps[AXIS_PITCH] = 100.0f;
    run(&f, &in, 20);
    CHECK(f.motor[1] > f.motor[0] && f.motor[3] > f.motor[2]);
    in.gyro_dps[AXIS_PITCH] = 0.0f;

    /* Yaw-Stick rechts -> Soll-Gierrate negativ (im Uhrzeigersinn). Dafuer muessen die
       gegen den Uhrzeigersinn drehenden Propeller (Betaflight "props in": M2, M3) schneller werden */
    pid_reset(&f.pid[AXIS_YAW]);
    set_sticks(&in, 1200, CRSF_CHANNEL_MAX);
    in.channels[CH_YAW] = 1500;
    run(&f, &in, 20);
    CHECK(f.setpoint[AXIS_YAW] < -100.0f);
    CHECK(f.motor[1] > f.motor[0] && f.motor[2] > f.motor[3]);
    /* Roll-Stick rechts -> Soll positiv, linke Motoren (M3, M4) schneller */
    pid_reset(&f.pid[AXIS_YAW]);
    set_sticks(&in, 1200, CRSF_CHANNEL_MAX);
    in.channels[CH_ROLL] = 1500;
    run(&f, &in, 20);
    CHECK(f.setpoint[AXIS_ROLL] > 100.0f);
    CHECK(f.motor[2] > f.motor[0] && f.motor[3] > f.motor[1]);
    /* Pitch-Stick vorne -> Soll positiv (Nase runter), hintere Motoren (M1, M3) schneller */
    pid_reset(&f.pid[AXIS_ROLL]);
    set_sticks(&in, 1200, CRSF_CHANNEL_MAX);
    in.channels[CH_PITCH] = 1500;
    run(&f, &in, 20);
    CHECK(f.setpoint[AXIS_PITCH] > 100.0f);
    CHECK(f.motor[0] > f.motor[1] && f.motor[2] > f.motor[3]);
    set_sticks(&in, 1200, CRSF_CHANNEL_MAX);
    for (int a = 0; a < 3; a++) pid_reset(&f.pid[a]);

    /* Failsafe: keine Pakete -> sofort aus */
    in.rc_valid = false;
    run(&f, &in, 1);
    CHECK(!f.armed && f.failsafe);
    for (int i = 0; i < 4; i++) CHECK(f.dshot[i] == 0);

    /* Verbindung zurueck, Schalter noch an: bleibt aus */
    in.rc_valid = true;
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MAX);
    run(&f, &in, 10);
    CHECK(!f.armed);

    /* Mit Gas oben darf nicht gearmt werden */
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MIN);
    run(&f, &in, 5);
    set_sticks(&in, 1200, CRSF_CHANNEL_MAX);
    run(&f, &in, 5);
    CHECK(!f.armed);

    /* Kalibrierung startet neu, wenn die Drohne bewegt wird */
    flight_init(&f, &cfg);
    for (int i = 0; i < 1500; i++) {
        in.gyro_dps[AXIS_ROLL] = (i % 100 < 50) ? 20.0f : -20.0f;
        flight_step(&f, &in);
    }
    CHECK(!f.calibrated);

    /* Arm-Sperre (USB-Download): Schalterwechsel armt nicht */
    flight_init(&f, &cfg);
    memset(&in, 0, sizeof(in));
    in.acc_g[2] = 1.0f;
    in.rc_valid = true;
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MIN);
    run(&f, &in, 1500);
    in.arm_inhibit = true;
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MAX);
    run(&f, &in, 10);
    CHECK(!f.armed);

    /* Zwangs-Disarm (Gyro-Ausfall): bleibt aus, bis der Schalter neu betaetigt wird */
    in.arm_inhibit = false;
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MIN);
    run(&f, &in, 5);
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MAX);
    run(&f, &in, 5);
    CHECK(f.armed);
    flight_force_disarm(&f);
    CHECK(!f.armed && f.dshot[0] == 0);
    run(&f, &in, 50);
    CHECK(!f.armed);
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MIN);
    run(&f, &in, 5);
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MAX);
    run(&f, &in, 5);
    CHECK(f.armed);
}

/* ---------- Neue Funktionen der Flugsteuerung ---------- */

static void arm_now(flight_t *f, flight_input_t *in, uint16_t thr)
{
    set_sticks(in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MIN);
    run(f, in, 5);
    set_sticks(in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MAX);
    run(f, in, 5);
    in->channels[CH_THROTTLE] = thr;
}

static void test_flight_features(void)
{
    printf("Flugsteuerung: Airmode, Runaway, Motortest, ACC, Konfiguration\n");
    flight_config_t cfg;
    flight_default_config(&cfg);
    flight_t f;
    flight_input_t in;
    memset(&in, 0, sizeof(in));
    in.acc_g[2] = 1.0f;
    in.rc_valid = true;

    /* I-Grenzen wie Betaflight: 80 % von 500 (Roll/Pitch) bzw. 400 (Yaw); Yaw-P mit 100-Hz-Tiefpass */
    flight_init(&f, &cfg);
    CHECK_NEAR(f.pid[AXIS_ROLL].i_limit, 400.0f, 1e-3);
    CHECK_NEAR(f.pid[AXIS_YAW].i_limit, 320.0f, 1e-3);
    CHECK(f.pid[AXIS_YAW].p_lpf_on && !f.pid[AXIS_ROLL].p_lpf_on);
    {
        pid_runtime_t r = { .i_factor = 1, .d_factor = 1, .stabilise = true };
        const float p_yaw = pid_update(&f.pid[AXIS_YAW], 100.0f, 0.0f, &r);   /* erster Schritt gedaempft */
        CHECK(f.pid[AXIS_YAW].p > 0.0f && f.pid[AXIS_YAW].p < 0.5f * f.pid[AXIS_YAW].kp * 100.0f);
        (void)p_yaw;
    }

    /* Gas unten, Airmode noch nicht aktiv: keine Regelung (Motoren nur Leerlauf) */
    flight_init(&f, &cfg);
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MIN);
    run(&f, &in, 1100);
    arm_now(&f, &in, CRSF_CHANNEL_MIN);
    CHECK(f.armed && !f.airmode_active);
    in.gyro_dps[AXIS_ROLL] = 50.0f;
    run(&f, &in, 20);
    CHECK(f.dshot[0] == f.dshot[2]);
    /* nach einmal Gas > 25 % bleibt die Regelung auch bei Gas 0 aktiv (Flips) */
    in.channels[CH_THROTTLE] = 900;     /* ca. 44 % */
    run(&f, &in, 5);
    CHECK(f.airmode_active);
    in.channels[CH_THROTTLE] = CRSF_CHANNEL_MIN;
    run(&f, &in, 20);
    CHECK(f.dshot[0] > f.dshot[2]);
    in.gyro_dps[AXIS_ROLL] = 0.0f;

    /* Runaway-Schutz: vor dem Abheben dreht die Drohne weg, Regler am Anschlag -> disarm */
    flight_init(&f, &cfg);
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MIN);
    run(&f, &in, 1100);
    arm_now(&f, &in, 400);              /* ca. 14 %: Regelung aktiv, aber noch nicht abgehoben */
    in.gyro_dps[AXIS_ROLL] = 500.0f;    /* P allein: 45 * 0.032 * 500 = 720 > 600 */
    run(&f, &in, 300);
    CHECK(!f.armed && f.runaway_triggered);
    in.gyro_dps[AXIS_ROLL] = 0.0f;
    /* ohne Schutz bleibt sie armed */
    cfg.runaway_prevention = 0.0f;
    flight_init(&f, &cfg);
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MIN);
    run(&f, &in, 1100);
    arm_now(&f, &in, 400);
    in.gyro_dps[AXIS_ROLL] = 500.0f;
    run(&f, &in, 300);
    CHECK(f.armed);
    in.gyro_dps[AXIS_ROLL] = 0.0f;
    cfg.runaway_prevention = 1.0f;

    /* Anti-Windup: Bei Saettigung (mix_range > 1) waechst I nicht weiter */
    flight_init(&f, &cfg);
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MIN);
    run(&f, &in, 1100);
    arm_now(&f, &in, 1200);
    cfg.runaway_prevention = 0.0f;
    f.cfg.runaway_prevention = 0.0f;
    f.runaway_armed = false;
    in.gyro_dps[AXIS_ROLL] = 2000.0f;
    run(&f, &in, 50);
    CHECK(f.mix_range >= 1.0f);
    const float i_before = f.pid[AXIS_ROLL].i_term;
    run(&f, &in, 50);
    CHECK_NEAR(f.pid[AXIS_ROLL].i_term, i_before, 1.0);
    in.gyro_dps[AXIS_ROLL] = 0.0f;
    cfg.runaway_prevention = 1.0f;

    /* Motortest: nur disarmed, nur angeforderter Motor, gesperrt bei arm_inhibit */
    flight_init(&f, &cfg);
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MIN);
    in.motor_test = true;
    in.motor_test_value[0] = 0; in.motor_test_value[1] = 0.2f;
    in.motor_test_value[2] = 0; in.motor_test_value[3] = 0;
    run(&f, &in, 2);
    CHECK(f.dshot[1] > 48 && f.dshot[0] == 0 && f.dshot[2] == 0);
    in.arm_inhibit = true;
    run(&f, &in, 1);
    CHECK(f.dshot[1] == 0);
    in.arm_inhibit = false;
    in.motor_test = false;

    /* ACC-Kalibrierung */
    flight_init(&f, &cfg);
    in.acc_g[0] = 0.02f; in.acc_g[1] = -0.03f; in.acc_g[2] = 1.05f;
    run(&f, &in, 1100);
    flight_start_acc_calibration(&f);
    run(&f, &in, 600);
    CHECK(f.acc_cal_done);
    CHECK_NEAR(f.cfg.acc_bias[0], 0.02, 1e-4);
    CHECK_NEAR(f.cfg.acc_bias[1], -0.03, 1e-4);
    CHECK_NEAR(f.cfg.acc_bias[2], 0.05, 1e-4);
    run(&f, &in, 3000);
    CHECK(fabsf(f.attitude_deg[0]) < 0.5f && fabsf(f.attitude_deg[1]) < 0.5f);
    in.acc_g[0] = 0; in.acc_g[1] = 0; in.acc_g[2] = 1.0f;

    /* Neue Konfiguration uebernehmen: Kalibrierung bleibt, armed -> abgelehnt */
    flight_config_t c2 = cfg;
    c2.pid_p[AXIS_ROLL] = 60;
    CHECK(flight_apply_config(&f, &c2));
    CHECK(f.calibrated);
    CHECK_NEAR(f.pid[AXIS_ROLL].kp, 60 * PID_PTERM_SCALE, 1e-6);
    arm_now(&f, &in, CRSF_CHANNEL_MIN);
    CHECK(f.armed);
    CHECK(!flight_apply_config(&f, &cfg));
}

/* ---------- Arming-Sperrgruende, Motor-Zuordnung, Gyro-Kalibrierung ---------- */

static void test_arm_block_and_outputs(void)
{
    printf("Arming-Sperrgruende, Motor-Zuordnung, Gyro-Kalibrierung\n");
    flight_config_t cfg;
    flight_default_config(&cfg);
    flight_t f;
    flight_input_t in;
    memset(&in, 0, sizeof(in));
    in.acc_g[2] = 1.0f;

    /* ohne Empfaenger: NO_RX + SWITCH + GYRO_CAL */
    flight_init(&f, &cfg);
    run(&f, &in, 1);
    CHECK(f.arm_block & ARM_BLOCK_NO_RX);
    CHECK(f.arm_block & ARM_BLOCK_SWITCH);
    CHECK(f.arm_block & ARM_BLOCK_GYRO_CAL);

    /* Empfaenger da, Schalter aus, kalibriert: keine Sperre */
    in.rc_valid = true;
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MIN);
    run(&f, &in, 1100);
    CHECK(f.arm_block == 0);

    /* Gas oben */
    in.channels[CH_THROTTLE] = 1000;
    run(&f, &in, 1);
    CHECK(f.arm_block == ARM_BLOCK_THROTTLE);
    in.channels[CH_THROTTLE] = CRSF_CHANNEL_MIN;

    /* USB-Sperre, ACC-Kalibrierung, Motortest */
    in.arm_inhibit = true; run(&f, &in, 1);
    CHECK(f.arm_block == ARM_BLOCK_USB);
    in.arm_inhibit = false;
    in.motor_test = true; run(&f, &in, 1);
    CHECK(f.arm_block == ARM_BLOCK_MOTOR_TEST);
    /* Schalter waehrend Motortest eingeschaltet -> darf nach dem Test NICHT von selbst armen */
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MAX);
    run(&f, &in, 5);
    CHECK(!f.armed);
    in.motor_test = false;
    run(&f, &in, 5);
    CHECK(!f.armed && (f.arm_block & ARM_BLOCK_SWITCH));
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MIN);
    run(&f, &in, 2);
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MAX);
    run(&f, &in, 2);
    CHECK(f.armed && f.arm_block == 0);
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MIN);
    run(&f, &in, 2);

    /* schraeg */
    flight_init(&f, &cfg);
    in.acc_g[0] = 0.0f; in.acc_g[1] = 0.7f; in.acc_g[2] = 0.7f;    /* ca. 45 Grad */
    run(&f, &in, 2000);                                     /* 2 s reichen (schnelle Gewichtung am Boden) */
    CHECK(fabsf(f.attitude_deg[0]) > 40.0f);
    CHECK(f.arm_block & ARM_BLOCK_ANGLE);
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MAX);
    run(&f, &in, 5);
    CHECK(!f.armed);
    /* Erstflug 21.12.2026, Log 9: Schalter bleibt an, Drohne wird wieder flach -> darf NICHT von selbst armen */
    in.acc_g[1] = 0.0f; in.acc_g[2] = 1.0f;
    run(&f, &in, 2000);
    CHECK(fabsf(f.attitude_deg[0]) < 10.0f);
    CHECK(!f.armed && (f.arm_block & ARM_BLOCK_SWITCH));
    /* Schalter aus und wieder ein: armt normal */
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MIN);
    run(&f, &in, 5);
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MAX);
    run(&f, &in, 2);
    CHECK(f.armed);
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MIN);
    run(&f, &in, 2);

    /* Gyro neu kalibrieren: nur disarmed */
    flight_init(&f, &cfg);
    run(&f, &in, 1100);
    CHECK(f.calibrated);
    in.gyro_dps[0] = 1.5f;
    CHECK(flight_start_gyro_calibration(&f));
    CHECK(!f.calibrated && (f.arm_block == 0 || 1));
    run(&f, &in, 1);
    CHECK(f.arm_block & ARM_BLOCK_GYRO_CAL);
    run(&f, &in, 1100);
    CHECK(f.calibrated);
    CHECK_NEAR(f.gyro_bias[0], 1.5f, 1e-3);
    in.gyro_dps[0] = 0.0f;
    arm_now(&f, &in, CRSF_CHANNEL_MIN);
    CHECK(f.armed);
    CHECK(!flight_start_gyro_calibration(&f));
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MIN);
    run(&f, &in, 2);

    /* Motor-Zuordnung */
    CHECK(flight_motor_map_valid(&cfg));
    flight_config_t c2 = cfg;
    c2.motor_out[0] = 3; c2.motor_out[1] = 1; c2.motor_out[2] = 4; c2.motor_out[3] = 2;
    CHECK(flight_motor_map_valid(&c2));
    flight_init(&f, &c2);
    f.dshot[0] = 100; f.dshot[1] = 200; f.dshot[2] = 300; f.dshot[3] = 400;
    uint16_t out[4];
    flight_map_outputs(&f, out);
    CHECK(out[2] == 100 && out[0] == 200 && out[3] == 300 && out[1] == 400);
    c2.motor_out[3] = 1;                                   /* doppelt -> ungueltig */
    CHECK(!flight_motor_map_valid(&c2));
    flight_init(&f, &c2);
    f.dshot[0] = 100;
    flight_map_outputs(&f, out);
    CHECK(out[0] == 0 && out[1] == 0 && out[2] == 0 && out[3] == 0);
    run(&f, &in, 1100);
    CHECK(f.arm_block & ARM_BLOCK_MOTOR_MAP);
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MAX);
    run(&f, &in, 5);
    CHECK(!f.armed);

    /* Parameter der Zuordnung */
    flight_config_t a;
    flight_default_config(&a);
    CHECK(params_set(&a, "motor1_out", "4"));
    CHECK(!params_set(&a, "motor1_out", "2.5"));
    CHECK(!params_set(&a, "motor1_out", "5"));
    CHECK(params_set(&a, "rx_uart", "6"));
    CHECK(!params_set(&a, "rx_uart", "5"));
    CHECK(params_set(&a, "rx_uart", "0"));
    CHECK(params_set(&a, "vbat_scale", "112"));
    CHECK(a.vbat_scale == 112.0f);
    /* p_roll darf weiterhin Nachkommastellen haben (nur die Zuordnungen sind ganzzahlig) */
    CHECK(params_set(&a, "gyro_lpf1_hz", "87.5"));
}

/* ---------- Schalter wie Betaflight aux (Kanal + Bereich) ---------- */

static void test_switches(void)
{
    printf("Arm- und Angle-Schalter (Kanal, Bereich)\n");
    CHECK_NEAR(crsf_to_us(172), 987.5, 0.01);
    CHECK_NEAR(crsf_to_us(992), 1500.0, 0.01);
    CHECK_NEAR(crsf_to_us(1811), 2011.875, 0.001);
    uint16_t ch[CRSF_NUM_CHANNELS];
    for (int i = 0; i < 16; i++) ch[i] = 992;
    ch[6] = 172;                                     /* Kanal 7 unten */
    CHECK(flight_switch_active(ch, 7, 900, 1125));
    CHECK(!flight_switch_active(ch, 7, 1700, 2100));
    CHECK(!flight_switch_active(ch, 0, 900, 2100)); /* aus */
    CHECK(!flight_switch_active(ch, 17, 900, 2100));

    /* Rubens Betaflight-Einstellung: Arm Kanal 5 1700-2100, Angle Kanal 7 unten (900-1125) */
    flight_config_t cfg;
    flight_default_config(&cfg);
    CHECK(params_set(&cfg, "angle_ch", "7"));
    CHECK(params_set(&cfg, "angle_min_us", "900"));
    CHECK(params_set(&cfg, "angle_max_us", "1125"));
    CHECK(!params_set(&cfg, "angle_ch", "6.5"));
    flight_t f;
    flight_init(&f, &cfg);
    flight_input_t in;
    memset(&in, 0, sizeof(in));
    in.acc_g[2] = 1.0f;
    in.rc_valid = true;
    set_sticks(&in, CRSF_CHANNEL_MIN, CRSF_CHANNEL_MIN);
    in.channels[6] = 1811;                           /* Kanal 7 oben -> Rate */
    run(&f, &in, 1100);
    CHECK(f.mode == MODE_RATE);
    in.channels[6] = 172;                            /* unten -> Angle */
    run(&f, &in, 2);
    CHECK(f.mode == MODE_ANGLE);
    /* Arm bei 1600 us: unter 1700 -> nicht armen */
    in.channels[CH_ARM] = 1440;                      /* 1405 us */
    run(&f, &in, 3);
    in.channels[CH_ARM] = 1306;                      /* ca. 1696 us */
    run(&f, &in, 3);
    CHECK(!f.armed);
    in.channels[CH_ARM] = 1811;
    run(&f, &in, 3);
    CHECK(f.armed);
}

/* ---------- CRSF-Telemetrie und Live-Daten fuer den Configurator ---------- */

static char sample_dir[512];   /* Ordner fuer Beispieldateien (wie sample_log.bin), leer = keine */

static FILE *sample_file(const char *name)
{
    if (!sample_dir[0]) return NULL;
    char path[600];
    snprintf(path, sizeof(path), "%s/%s", sample_dir, name);
    return fopen(path, "w");
}

static void test_telemetry(void)
{
    printf("CRSF-Telemetrie, Live-Daten, maschinenlesbare Parameter\n");
    uint8_t fr[CRSF_TELEMETRY_MAX];
    uint32_t n = crsf_build_battery(fr, 15.24f, 0.0f, 0, 80);
    CHECK(n == 12);
    CHECK(fr[0] == 0xC8 && fr[1] == 10 && fr[2] == CRSF_FRAMETYPE_BATTERY);
    CHECK(fr[3] == 0 && fr[4] == 152);                        /* 15.2 V, Big Endian */
    CHECK(fr[10] == 80);
    CHECK(fr[11] == crsf_crc8(&fr[2], 9));
    /* eigener Parser muss das Paket als gueltig erkennen */
    crsf_parser_t p;
    crsf_parser_init(&p);
    uint16_t ch[CRSF_NUM_CHANNELS];
    crsf_result_t r = CRSF_NONE;
    for (uint32_t i = 0; i < n; i++) r = crsf_parser_feed(&p, fr[i], ch, NULL);
    CHECK(r == CRSF_OTHER && p.crc_errors == 0);
    n = crsf_build_flight_mode(fr, "ACRO");
    CHECK(n == 4 + 5);
    CHECK(fr[2] == CRSF_FRAMETYPE_FLIGHT_MODE && fr[3] == 'A' && fr[7] == 0);
    for (uint32_t i = 0; i < n; i++) r = crsf_parser_feed(&p, fr[i], ch, NULL);
    CHECK(r == CRSF_OTHER && p.crc_errors == 0);

    /* Akku-Schaetzung: 4S (CNHL 1800 mAh) */
    CHECK(tlm_battery_cells(16.8f) == 4 && tlm_battery_cells(14.0f) == 4 && tlm_battery_cells(13.3f) == 4);
    CHECK(tlm_battery_cells(12.6f) == 3 && tlm_battery_cells(0.3f) == 0 && tlm_battery_cells(25.2f) == 6);
    CHECK(tlm_battery_percent(16.8f) == 100 && tlm_battery_percent(13.2f) == 0);
    CHECK(tlm_battery_percent(15.0f) > 40 && tlm_battery_percent(15.0f) < 60);
    CHECK(tlm_battery_cells(9.0f) == 3 && tlm_battery_cells(21.0f) == 5);
    CHECK(tlm_battery_percent_cells(12.0f, 4) == 0);

    /* Live-Zeile: gleich viele Felder wie die Kopfzeile, Werte skaliert */
    char head[512], line[512];
    tlm_format_header(head, sizeof(head));
    tlm_t t;
    memset(&t, 0, sizeof(t));
    t.t_ms = 12345; t.armed = 1; t.arm_block = ARM_BLOCK_THROTTLE;
    t.att_deg[0] = -12.34f; t.gyro_dps[2] = 250.06f; t.acc_g[2] = 0.998f;
    t.throttle = 0.5f; t.motor[3] = 2047; t.rc[4] = 1811; t.vbat_v = 16.8f;
    t.rx_uart = 2; t.out[1] = 99;
    const int len = tlm_format(&t, line, sizeof(line));
    CHECK(len > 0 && len < 400);
    int commas_h = 0, commas_t = 0;
    for (const char *c = head; *c; c++) commas_h += (*c == ',');
    for (const char *c = line; *c; c++) commas_t += (*c == ',');
    CHECK(commas_h == commas_t);
    CHECK(strncmp(line, "$T,12345,1,", 11) == 0);
    /* einzelne Felder ueber den Namen pruefen */
    {
        char hb[512], lb[512];
        strcpy(hb, head); strcpy(lb, line);
        const char *want[] = { "arm_block", "att_r", "gyro_y", "acc_z", "thr", "m4", "ch5",
                               "vbat_mv", "rx_uart", "out2" };
        const long val[] = { ARM_BLOCK_THROTTLE, -123, 2501, 998, 500, 2047, 1811, 16800, 2, 99 };
        char *names[64]; long vals[64]; int nn = 0, nv = 0;
        for (char *tok = strtok(hb, ","); tok && nn < 64; tok = strtok(NULL, ",")) names[nn++] = tok;
        for (char *tok = strtok(lb, ","); tok && nv < 64; tok = strtok(NULL, ",")) vals[nv++] = atol(tok);
        CHECK(nn == nv);
        for (unsigned k = 0; k < sizeof(want) / sizeof(want[0]); k++) {
            int idx = -1;
            for (int i = 0; i < nn; i++) if (!strcmp(names[i], want[k])) idx = i;
            CHECK(idx > 0);
            if (idx > 0) { checks++; if (vals[idx] != val[k]) { failures++; printf("  FEHLER Feld %s = %ld, erwartet %ld\n", want[k], vals[idx], val[k]); } }
        }
    }
    /* Beispielzeilen fuer den Test des Configurators (tools/configurator/test) */
    {
        FILE *fp = sample_file("tlm_sample.txt");
        if (fp) { fprintf(fp, "%s\n%s\n", head, line); fclose(fp); }
    }

    /* Parameterliste: "$P,name,wert,min,max,nachkomma,standard" */
    flight_config_t cfg, def;
    flight_default_config(&cfg);
    flight_default_config(&def);
    cfg.pid_p[0] = 52;
    char buf[96];
    const int i = params_find("p_roll");
    params_format_machine(&cfg, &def, i, buf, sizeof(buf));
    CHECK(strcmp(buf, "$P,p_roll,52,0.00,250.00,0,45") == 0);
    params_format_machine(&cfg, &def, params_find("acc_bias_x"), buf, sizeof(buf));
    CHECK(strcmp(buf, "$P,acc_bias_x,0.0000,-0.5000,0.5000,4,0.0000") == 0);
    {
        FILE *fp = sample_file("params_sample.txt");
        if (fp) {
            for (int k = 0; k < params_count(); k++) {
                params_format_machine(&cfg, &def, k, buf, sizeof(buf));
                fprintf(fp, "%s\n", buf);
            }
            fclose(fp);
        }
    }
}

/* ---------- Einstellungen ---------- */

static void test_params(void)
{
    printf("Einstellungen\n");
    float v;
    CHECK(params_parse_float("12.5", &v) && v == 12.5f);
    CHECK(params_parse_float("-0.25", &v) && v == -0.25f);
    CHECK(params_parse_float(" 7 ", &v) && v == 7.0f);
    CHECK(!params_parse_float("abc", &v));
    CHECK(!params_parse_float("1.2.3", &v));
    CHECK(!params_parse_float("", &v));

    flight_config_t a, b;
    flight_default_config(&a);
    CHECK(params_set(&a, "p_roll", "52"));
    CHECK(a.pid_p[AXIS_ROLL] == 52.0f);
    CHECK(params_set(&a, "gyro_sign_yaw", "-1"));
    CHECK(!params_set(&a, "gyro_sign_yaw", "0.5"));     /* nur +1/-1 */
    CHECK(!params_set(&a, "p_roll", "999"));             /* ausserhalb */
    CHECK(!params_set(&a, "gibts_nicht", "1"));
    CHECK(params_set(&a, "roll_expo", "0.35"));
    CHECK(params_set(&a, "acc_bias_x", "0.0123"));

    char line[64];
    params_format(&a, params_find("p_roll"), line, sizeof(line));
    CHECK(strcmp(line, "p_roll = 52") == 0);

    /* Text speichern und laden ergibt dieselben Werte */
    char buf[4096];
    const int n = params_serialize(&a, buf, sizeof(buf));
    CHECK(n > 0);
    flight_default_config(&b);
    CHECK(params_deserialize(&b, buf, n) == params_count());
    for (int i = 0; i < params_count(); i++) {
        CHECK_NEAR(params_get(&a, i), params_get(&b, i), 1e-4);
    }
    /* unbekannte und kaputte Zeilen werden ignoriert */
    const char *txt = "p_roll=33\nfoo=1\nkaputt\ni_roll=xx\nd_roll=20";
    flight_default_config(&b);
    CHECK(params_deserialize(&b, txt, (int)strlen(txt)) == 2);
    CHECK(b.pid_p[AXIS_ROLL] == 33.0f && b.pid_d[AXIS_ROLL] == 20.0f && b.pid_i[AXIS_ROLL] == 80.0f);
    /* alle Standardwerte liegen im erlaubten Bereich */
    flight_default_config(&b);
    for (int i = 0; i < params_count(); i++) {
        const param_def_t *d = params_def(i);
        const float x = params_get(&b, i);
        if (x < d->min || x > d->max) { printf("  Standardwert ausserhalb: %s\n", d->name); failures++; }
        checks++;
    }
    CHECK(params_crc32("123456789", 9) == 0xCBF43926u);   /* Pruefwert CRC-32 */

    /* Speicherblock: packen, entpacken, Beschaedigung erkennen */
    static uint8_t blob[4096];
    flight_default_config(&a);
    a.pid_d[AXIS_PITCH] = 41;
    const int bl = params_pack(&a, blob, sizeof(blob));
    CHECK(bl > PARAMS_HEADER);
    flight_default_config(&b);
    CHECK(params_unpack(&b, blob, bl) == params_count());
    CHECK(b.pid_d[AXIS_PITCH] == 41.0f);
    blob[PARAMS_HEADER + 5] ^= 0x20;
    flight_default_config(&b);
    CHECK(params_unpack(&b, blob, bl) == -1);
    CHECK(b.pid_d[AXIS_PITCH] == 34.0f);
    memset(blob, 0xFF, 64);                          /* geloeschter Flash */
    CHECK(params_unpack(&b, blob, 64) == -1);
}

/* ---------- Logformat ---------- */

static void test_logrec(const char *sample_path)
{
    printf("Logformat\n");
    logrec_data_t d;
    memset(&d, 0, sizeof(d));
    d.t_us = 0x01020304u;
    d.flags = LOGREC_FLAG_ARMED | LOGREC_FLAG_ANGLE;
    d.setpoint_dps[0] = 123.45f; d.setpoint_dps[1] = -200.0f; d.setpoint_dps[2] = 5000.0f;
    d.gyro_dps[0] = -0.04f; d.gyro_dps[1] = 1.0f; d.gyro_dps[2] = -3276.8f;
    d.motor[0] = 48; d.motor[1] = 1000; d.motor[2] = 2047; d.motor[3] = 0;
    d.throttle = 0.4321f; d.vbat_v = 15.12f; d.link_quality = 99;

    uint8_t r[LOGREC_SIZE];
    logrec_encode_data(&d, r);
    CHECK(r[0] == LOGREC_TYPE_DATA);
    CHECK(r[1] == 0x05);
    CHECK(r[2] == 0x04 && r[5] == 0x01);
    CHECK((int16_t)(r[6] | (r[7] << 8)) == 1235);     /* 123.45 dps -> 1235 */
    CHECK((int16_t)(r[8] | (r[9] << 8)) == -2000);
    CHECK((int16_t)(r[10] | (r[11] << 8)) == 32767);  /* begrenzt */
    CHECK((int16_t)(r[12] | (r[13] << 8)) == 0);
    CHECK((int16_t)(r[16] | (r[17] << 8)) == -32768);
    CHECK((r[22] | (r[23] << 8)) == 2047);
    CHECK((r[26] | (r[27] << 8)) == 4321);
    CHECK((r[28] | (r[29] << 8)) == 15120);
    CHECK(r[30] == 99);
    CHECK(logrec_crc_ok(r));
    r[10] ^= 1;
    CHECK(!logrec_crc_ok(r));

    logrec_header_t h = { .git_hash = 0xDEADBEEFu, .loop_hz = 1000, .log_hz = 1000,
        .pid = { {45, 80, 30}, {47, 84, 34}, {45, 80, 0} },
        .max_rate_dps = 400, .gyro_lpf_hz = 150, .dterm_lpf_hz = 75,
        .ff = { 120, 125, 0 }, .flags = 0x05 };
    logrec_encode_header(&h, r);
    CHECK(r[0] == LOGREC_TYPE_HEADER && r[1] == LOGREC_VERSION);
    CHECK(r[2] == 0xEF && r[5] == 0xDE);
    CHECK(r[10] == 45 && r[13] == 47 && r[18] == 0);
    CHECK(r[23] == 120 && r[25] == 125 && r[29] == 0x05);
    CHECK(logrec_crc_ok(r));

    /* Beispieldatei fuer den Python-Test (Kopf + 20 Datensaetze + Fuellung) */
    if (sample_path) {
        FILE *fp = fopen(sample_path, "wb");
        if (fp) {
            logrec_encode_header(&h, r);
            fwrite(r, 1, LOGREC_SIZE, fp);
            for (int i = 0; i < 20; i++) {
                d.t_us = 1000000u + (uint32_t)i * 1000u;
                d.setpoint_dps[0] = (float)i * 10.0f;
                d.gyro_dps[0] = (float)i * 9.5f;
                d.setpoint_dps[2] = 0.0f; d.gyro_dps[2] = 0.0f;
                logrec_encode_data(&d, r);
                fwrite(r, 1, LOGREC_SIZE, fp);
            }
            logrec_encode_pad(r);
            for (int i = 0; i < 3; i++) fwrite(r, 1, LOGREC_SIZE, fp);
            fclose(fp);
        }
    }
}

/* ---------- Blackbox mit simuliertem Flash ---------- */

#define SIM_CAP (4u * BB_BLOCK_SIZE)
static uint8_t sim[SIM_CAP];
static int sim_programs, sim_bad_program;

static bool sim_read(uint32_t a, uint8_t *b, uint32_t n) { memcpy(b, &sim[a], n); return a + n <= SIM_CAP; }
static bool sim_prog(uint32_t a, const uint8_t *b)
{
    sim_programs++;
    for (uint32_t i = 0; i < BB_PAGE_SIZE; i++) {
        if ((sim[a + i] & b[i]) != b[i]) sim_bad_program++;  /* NOR: nur 1 -> 0 */
        sim[a + i] &= b[i];
    }
    return true;
}
static bool sim_erase_block(uint32_t a) { memset(&sim[a], 0xFF, BB_BLOCK_SIZE); return true; }
static bool sim_erase_chip(void) { memset(sim, 0xFF, SIM_CAP); return true; }
static const bb_flash_ops_t sim_ops = { sim_read, sim_prog, sim_erase_block, sim_erase_chip, SIM_CAP };

static void test_blackbox(void)
{
    printf("Blackbox\n");
    blackbox_t bb;
    uint8_t rec[LOGREC_SIZE];
    logrec_data_t d;
    memset(&d, 0, sizeof(d));

    memset(sim, 0xFF, sizeof(sim));
    CHECK(bb_init(&bb, &sim_ops));
    CHECK(bb_used_bytes(&bb) == 0 && !bb.full);

    /* 20 Datensaetze = 2.5 Seiten; nach flush 3 Seiten */
    for (int i = 0; i < 20; i++) { d.t_us = (uint32_t)i; logrec_encode_data(&d, rec); bb_append(&bb, rec); }
    CHECK(bb_used_bytes(&bb) == 2 * BB_PAGE_SIZE);
    bb_flush(&bb);
    CHECK(bb_used_bytes(&bb) == 3 * BB_PAGE_SIZE);
    CHECK(sim[2 * BB_PAGE_SIZE + 4 * LOGREC_SIZE] == LOGREC_TYPE_PAD);
    bb_flush(&bb);                                   /* leerer Puffer: nichts schreiben */
    CHECK(bb_used_bytes(&bb) == 3 * BB_PAGE_SIZE);

    /* Neustart: Ende wird wiedergefunden */
    blackbox_t bb2;
    CHECK(bb_init(&bb2, &sim_ops));
    CHECK(bb_used_bytes(&bb2) == 3 * BB_PAGE_SIZE);

    /* teilweise beschriebene Seite (Stromausfall) wird uebersprungen */
    sim[3 * BB_PAGE_SIZE + 100] = 0x12;
    CHECK(bb_init(&bb2, &sim_ops));
    CHECK(bb_used_bytes(&bb2) == 4 * BB_PAGE_SIZE);

    /* Flash fuellen: danach voll, weitere Saetze werden verworfen */
    for (uint32_t i = 0; i < SIM_CAP / LOGREC_SIZE; i++) { logrec_encode_data(&d, rec); bb_append(&bb2, rec); }
    CHECK(bb2.full);
    CHECK(bb2.records_dropped > 0);
    CHECK(bb_used_bytes(&bb2) <= SIM_CAP);
    CHECK(sim_bad_program == 0);

    /* Loeschen des benutzten Bereichs */
    CHECK(bb_erase_used(&bb2, NULL));
    CHECK(bb_used_bytes(&bb2) == 0 && !bb2.full);
    CHECK(bb_init(&bb2, &sim_ops));
    CHECK(bb_used_bytes(&bb2) == 0);

    /* Voller Flash wird beim Start erkannt */
    memset(sim, 0xA5, sizeof(sim));
    CHECK(bb_init(&bb2, &sim_ops));
    CHECK(bb2.full);
}

/* ---------- Navigation ---------- */

static void le32(uint8_t *p, int32_t v)
{
    for (int k = 0; k < 4; k++) p[k] = (uint8_t)((uint32_t)v >> (8 * k));
}

static int ubx_pvt_frame(uint8_t f[100], int32_t lat, int32_t lon, uint8_t sats)
{
    memset(f, 0, 100);
    f[0] = 0xB5; f[1] = 0x62; f[2] = 0x01; f[3] = 0x07; f[4] = 92;
    uint8_t *b = &f[6];
    le32(&b[0], 123456); b[20] = 3; b[21] = 1; b[23] = sats;
    le32(&b[24], lon); le32(&b[28], lat); le32(&b[36], 420500); le32(&b[40], 1200); le32(&b[44], 2100);
    le32(&b[48], 1500); le32(&b[52], -2000); le32(&b[56], -500); le32(&b[60], 2500); le32(&b[64], 30686900);
    uint8_t ca = 0, cb = 0;
    for (int k = 2; k < 98; k++) { ca = (uint8_t)(ca + f[k]); cb = (uint8_t)(cb + ca); }
    f[98] = ca; f[99] = cb;
    return 100;
}

static void test_ubx(void)
{
    printf("GPS (UBX)\n");
    ubx_parser_t p;
    gps_fix_t fix;
    ubx_parser_init(&p);
    uint8_t f[100];
    const int n = ubx_pvt_frame(f, 475192000, -85411000, 14);
    int got = 0;
    const char *nmea = "$GNRMC,123519,A,4807.038,N*6A\r\n\xB5\xB5";      /* Text und halbes Sync davor */
    for (const char *c = nmea; *c; c++) got += ubx_parser_feed(&p, (uint8_t)*c, &fix);
    CHECK(got == 0);
    for (int i = 0; i < n; i++) got += ubx_parser_feed(&p, f[i], &fix);
    CHECK(got == 1);
    CHECK(fix.lat_e7 == 475192000 && fix.lon_e7 == -85411000);
    CHECK(fix.fix_ok && fix.fix_type == 3 && fix.sats == 14);
    CHECK_NEAR(fix.alt_msl_m, 420.5, 1e-3);
    CHECK_NEAR(fix.h_acc_m, 1.2, 1e-6);
    CHECK_NEAR(fix.vel_ned[1], -2.0, 1e-6);
    CHECK_NEAR(fix.course_deg, 306.869, 1e-3);

    /* jedes einzelne gekippte Bit wird erkannt, danach laeuft der Parser weiter */
    int wrong = 0;
    for (int i = 2; i < n; i++) {
        uint8_t bad[100];
        memcpy(bad, f, 100);
        bad[i] ^= 0x10;
        ubx_parser_init(&p);
        for (int k = 0; k < n; k++) wrong += ubx_parser_feed(&p, bad[k], &fix);
    }
    CHECK(wrong == 0);
    /* unbekanntes, zu langes Paket: kein Schreiben ueber den Puffer, danach wieder gueltig */
    ubx_parser_init(&p);
    const uint8_t longhdr[] = { 0xB5, 0x62, 0x0A, 0x04, 0x00, 0x04 };       /* 1024 Byte */
    for (unsigned k = 0; k < sizeof(longhdr); k++) ubx_parser_feed(&p, longhdr[k], &fix);
    for (int k = 0; k < 1026; k++) ubx_parser_feed(&p, 0xAA, &fix);
    got = 0;
    for (int k = 0; k < n; k++) got += ubx_parser_feed(&p, f[k], &fix);
    CHECK(got == 1);

    /* Einstellpaket: gueltige Pruefsumme, Laenge, Baudrate */
    uint8_t cfg[UBX_CONFIG_MAX];
    const uint32_t cn = ubx_build_config(cfg);
    CHECK(cn <= UBX_CONFIG_MAX && cn == 6u + (cfg[4] | (cfg[5] << 8)) + 2u);
    ubx_parser_init(&p);
    for (uint32_t k = 0; k < cn; k++) ubx_parser_feed(&p, cfg[k], &fix);
    CHECK(p.frames_ok == 1 && p.crc_errors == 0);
    CHECK(cfg[10] == 0x01 && cfg[13] == 0x40 && cfg[14] == 0x00 && cfg[15] == 0xC2 && cfg[16] == 0x01);
}

/* Feldvektor im Koerpersystem fuer Kurs/Neigung (Umkehrung von nav_on_mag) */
static void mag_for(float heading, float roll, float pitch, float out[3])
{
    const double h = heading * M_PI / 180, r = roll * M_PI / 180, p = pitch * M_PI / 180;
    const double hor = 0.21, down = 0.43;                    /* Schweiz: ca. 64 Grad Inklination */
    const double lx = hor * cos(h), ly = hor * sin(h), lz = -down;
    /* Ry(-p), dann Rx(-r) */
    const double x = lx * cos(p) - lz * sin(p), z1 = lx * sin(p) + lz * cos(p);
    out[0] = (float)x;
    out[1] = (float)(ly * cos(r) + z1 * sin(r));
    out[2] = (float)(-ly * sin(r) + z1 * cos(r));
}

/* Drehrichtung im ESC: genau die Befehlsfolge, die BLHeli_S erwartet, nur fuer einen Motor */
static void test_dshot_dir(void)
{
    printf("Drehrichtung im ESC\n");
    for (int motor = 0; motor < 4; motor++) for (int dir = 1; dir <= 2; dir++) {
        dshot_dir_t d = { 0, 0, 0 };
        dshot_dir_start(&d, motor, dir);
        /* ESC nachbilden: schaut alle 10 ms nach, fuehrt nach mindestens 7 gleichen Befehlen einmal aus */
        int cmd = 0, cnt = 0, dirs = 0, saves = 0, frames = 0, wrong = 0;
        while (d.step && frames < 2000) {
            uint16_t v[4];
            const bool tlm = dshot_dir_values(&d, v);
            for (int m = 0; m < 4; m++) if (m != motor && v[m]) wrong++;
            if (v[motor] >= DSHOT_MIN_THROTTLE || (v[motor] && !tlm)) wrong++;
            if (v[motor]) {
                if (v[motor] == cmd) cnt++; else { cmd = v[motor]; cnt = 0; }
            }
            if (frames % 10 == 9 && cmd && cnt >= 6) {
                if (cmd == 6 + dir && !saves) dirs++;
                else if (cmd == 12 && dirs) saves++;
                else wrong++;
                cmd = 0; cnt = 0;
            }
            dshot_dir_advance(&d);
            frames++;
        }
        CHECK(dirs == 1 && saves == 1 && wrong == 0 && d.step == 0);
    }
}

static void test_compass(void)
{
    printf("Kompass-Chips und Einbaurichtung\n");
    /* gleiches Feld (0.2, -0.1, -0.4 G) aus allen drei Chips */
    static const struct { mag_type_t t; double lsb; int ysign; } chips[] = {
        { MAG_QMC5883L, 3000, 1 }, { MAG_QMC5883P, 3750, 1 }, { MAG_IST8310, 330, -1 } };
    for (int c = 0; c < 3; c++) {
        const double f[3] = { 0.2, -0.1 * chips[c].ysign, -0.4 };
        uint8_t b[6];
        for (int k = 0; k < 3; k++) {
            const int16_t v = (int16_t)lround(f[k] * chips[c].lsb);
            b[2 * k] = (uint8_t)((uint16_t)v & 0xFF); b[2 * k + 1] = (uint8_t)((uint16_t)v >> 8);
        }
        float g[3];
        mag_convert(chips[c].t, b, g);
        CHECK_NEAR(g[0], 0.2, 2e-3); CHECK_NEAR(g[1], -0.1, 2e-3); CHECK_NEAR(g[2], -0.4, 2e-3);
    }
    /* Einbaurichtung: Modul in jeder der 8 Lagen, Nase bis 20 Grad neben Norden, mit Offset */
    const float off[3] = { 0.15f, -0.08f, 0.22f };
    for (int al = 0; al < 8; al++) for (int h = -20; h <= 20; h += 10) {
        float body[3], raw[3] = { 0, 0, 0 }, err;
        mag_for((float)h, 0, 0, body);
        for (int k = 0; k < 3; k++) {              /* Umkehrung der Drehung: transponieren */
            float e[3] = { 0, 0, 0 }, col[3];
            e[k] = 1;
            nav_align_mag(al, e, col);
            raw[k] = col[0] * body[0] + col[1] * body[1] + col[2] * body[2] + off[k];
        }
        CHECK(nav_find_align(raw, off, &err) == al);
        CHECK_NEAR(err, h, 0.1);
        /* nach dem Einstellen stimmt der Kurs */
        nav_t n;
        nav_config_t c;
        memset(&c, 0, sizeof(c));
        memcpy(c.mag_offset, off, sizeof(off));
        c.mag_align = (float)al;
        nav_init(&n);
        nav_on_mag(&n, &c, raw, 0, 0, 10);
        CHECK_NEAR(n.heading_deg, h < 0 ? h + 360 : h, 0.1);
    }
    float m[3], err;
    const float zero[3] = { 0, 0, 0 };
    mag_for(45, 0, 0, m);
    CHECK(nav_find_align(m, zero, &err) == -1);              /* zwischen zwei Richtungen */
    mag_for(0, 0, 0, m);
    for (int k = 0; k < 3; k++) m[k] *= 3.0f;
    CHECK(nav_find_align(m, zero, &err) == -1);              /* Magnet oder Strom in der Naehe */
}

static void test_nav(void)
{
    printf("Navigation\n");
    float d, b;
    /* 0.001 Grad Breite = 111.32 m, Laenge bei 47.5 Grad x cos */
    nav_distance_bearing(475000000, 85000000, 475010000, 85000000, &d, &b);
    CHECK_NEAR(d, 111.32, 0.05); CHECK_NEAR(b, 0.0, 0.01);
    nav_distance_bearing(475000000, 85000000, 475000000, 85010000, &d, &b);
    CHECK_NEAR(d, 111.32 * cos(47.5 * M_PI / 180), 0.05); CHECK_NEAR(b, 90.0, 0.01);
    nav_distance_bearing(475000000, 85000000, 474990000, 84990000, &d, &b);
    CHECK(b > 180.0f && b < 270.0f);
    nav_distance_bearing(0, 1799999000, 0, -1799999000, &d, &b);              /* ueber die Datumsgrenze */
    CHECK_NEAR(d, 22.26, 0.05); CHECK_NEAR(b, 90.0, 0.01);
    /* 1 cm Aufloesung bleibt erhalten (float allein koennte das nicht) */
    nav_distance_bearing(475000000, 85000000, 475000001, 85000000, &d, &b);
    CHECK_NEAR(d, 0.0111, 0.0005);

    /* Kurs in allen Richtungen, auch geneigt; gegen die Rotation der Lageschaetzung geprueft */
    nav_t n;
    nav_config_t c;
    memset(&c, 0, sizeof(c));
    nav_init(&n);
    float worst = 0;
    for (int h = 0; h < 360; h += 15) for (int r = -40; r <= 40; r += 20) for (int p = -40; p <= 40; p += 20) {
        float m[3];
        mag_for((float)h, (float)r, (float)p, m);
        nav_on_mag(&n, &c, m, (float)r, (float)p, 10);
        float e = fabsf(n.heading_deg - (float)h);
        if (e > 180) e = 360 - e;
        if (e > worst) worst = e;
    }
    CHECK(worst < 0.01f);
    /* gleiche Drehrichtung wie mahony: Schwerkraft muss nach dem Zurueckdrehen nach oben zeigen */
    {
        mahony_t a;
        mahony_init(&a, 5.0f, 0);
        const float ax = 0.3f, ay = -0.2f, az = 0.93f;
        for (int k = 0; k < 20000; k++) mahony_update(&a, 0, 0, 0, ax, ay, az, true, 0.001f);
        float r, p, y;
        mahony_get_euler_deg(&a, &r, &p, &y);
        const float g[3] = { ax, ay, az };                    /* "Feld" parallel zur Schwerkraft + Nord */
        nav_on_mag(&n, &c, g, r, p, 10);
        const float rr = r * DEG2RAD, pp = p * DEG2RAD;
        const float y1 = ay * cosf(rr) - az * sinf(rr), z1 = ay * sinf(rr) + az * cosf(rr);
        CHECK_NEAR(y1, 0, 1e-3); CHECK_NEAR(ax * cosf(pp) + z1 * sinf(pp), 0, 1e-3);
    }
    /* Einbaurichtung: jede Ausrichtung ist eine echte Drehung, Korrektur vor der Drehung */
    for (int al = 0; al < 8; al++) {
        const float ex[3] = { 1, 0, 0 }, ey[3] = { 0, 1, 0 }, ez[3] = { 0, 0, 1 };
        float X[3], Y[3], Z[3];
        nav_align_mag(al, ex, X); nav_align_mag(al, ey, Y); nav_align_mag(al, ez, Z);
        const float det = X[0] * (Y[1] * Z[2] - Y[2] * Z[1]) - Y[0] * (X[1] * Z[2] - X[2] * Z[1])
                        + Z[0] * (X[1] * Y[2] - X[2] * Y[1]);
        CHECK_NEAR(det, 1.0, 1e-6);
    }
    c.mag_offset[0] = 0.1f; c.mag_declination = 3.5f;
    const float north[3] = { 0.31f, 0, -0.43f };
    nav_on_mag(&n, &c, north, 0, 0, 10);
    CHECK_NEAR(n.heading_deg, 3.5, 1e-3);

    /* Barometer: Umrechnung mit Beispielkoeffizienten, Hoehe */
    const uint8_t cb[18] = { 0x0C, 0xDE, 0xFE, 0x14, 0xF8, 0x4F, 0x34, 0x6E, 0xF4, 0x4A, 0x04, 0x6D,
                             0xD8, 0xC4, 0x00, 0x53, 0xFB, 0x0E };
    dps310_coef_t k;
    dps310_parse_coef(cb, &k);
    CHECK(k.c0 == 205 && k.c1 == -258 && k.c00 == 85892 && k.c10 == -52114);
    CHECK(k.c01 == -2998 && k.c11 == 1133 && k.c20 == -10044 && k.c21 == 83 && k.c30 == -1266);
    const uint8_t raw[6] = { 0xFF, 0x05, 0xE4, 0x04, 0xD8, 0x00 };           /* P = -64028, T = 317440 */
    float pa, tc;
    dps310_compensate(&k, raw, &pa, &tc);
    const double P = -64028.0 / 253952, T = 317440.0 / 253952;
    CHECK_NEAR(pa, 85892 + P * (-52114 + P * (-10044 + P * -1266)) + T * -2998 + T * P * (1133 + P * 83), 0.05);
    CHECK_NEAR(tc, 102.5 - 258 * T, 1e-3);
    CHECK_NEAR(baro_altitude_m(101325, 101325), 0, 1e-6);
    CHECK_NEAR(baro_altitude_m(100129, 101325), 100.0, 0.5);

    /* Startpunkt nur beim Armen mit guter Position */
    ubx_parser_t up;
    gps_fix_t fix;
    uint8_t f[100];
    ubx_parser_init(&up);
    ubx_pvt_frame(f, 475192000, 85411000, 6);
    for (int i = 0; i < 100; i++) ubx_parser_feed(&up, f[i], &fix);
    nav_init(&n);
    nav_update(&n, false, 0);
    CHECK(!n.gps_ok && !n.home_ok && !n.mag_ok && !n.baro_ok);
    nav_on_gps(&n, &fix, 100);
    nav_update(&n, false, 110);
    CHECK(n.gps_ok && !n.home_ok);
    nav_update(&n, true, 120);
    CHECK(!n.home_ok);                                       /* 6 Satelliten sind zu wenig */
    fix.sats = 14;
    nav_on_gps(&n, &fix, 200);
    nav_update(&n, true, 210);
    CHECK(!n.home_ok);                                       /* in der Luft wird nicht nachgeholt */
    nav_update(&n, false, 220);
    nav_update(&n, true, 230);
    CHECK(n.home_ok && n.home_lat_e7 == 475192000);
    fix.lat_e7 += 10000;                                     /* 111 m nach Norden geflogen */
    nav_on_gps(&n, &fix, 300);
    nav_update(&n, true, 310);
    CHECK_NEAR(n.home_dist_m, 111.32, 0.05); CHECK_NEAR(n.home_bearing_deg, 180, 0.01);
    nav_update(&n, true, 900);
    CHECK(!n.gps_ok && n.home_ok);                           /* GPS weg: Startpunkt bleibt */
    /* Bodendruck wird beim Armen eingefroren, Unsinn verworfen */
    nav_init(&n);
    for (int i = 0; i < 200; i++) nav_on_baro(&n, 96000, 20, false, 10);
    nav_on_baro(&n, 95886, 20, true, 20);
    CHECK_NEAR(n.baro_alt_m, 9.95, 0.2);
    const float before = n.baro_alt_m;
    nav_on_baro(&n, NAN, 20, true, 30); nav_on_baro(&n, 0, 20, true, 30);
    CHECK(n.baro_alt_m == before);

    /* GPS-Telemetrie an die Funke */
    uint8_t fr[CRSF_TELEMETRY_MAX];
    CHECK(crsf_build_gps(fr, 475192000, -85411000, 10.0f, 271.5f, 420.0f, 14) == 19);
    CHECK(fr[1] == 17 && fr[2] == 0x02 && fr[17] == 14 && fr[18] == crsf_crc8(&fr[2], 16));
    CHECK((int32_t)(((uint32_t)fr[7] << 24) | ((uint32_t)fr[8] << 16) | ((uint32_t)fr[9] << 8) | fr[10]) == -85411000);
    CHECK(((fr[11] << 8) | fr[12]) == 360 && ((fr[13] << 8) | fr[14]) == 27150 && ((fr[15] << 8) | fr[16]) == 1420);

    /* Navigation ist ab Werk aus */
    flight_config_t def;
    flight_default_config(&def);
    CHECK(def.gps_uart == 0.0f && def.nav_i2c == 0.0f);

    /* Beispiel fuer die Log-Leser (Python, JavaScript) */
    nav_t s;
    nav_init(&s);
    s.gps = fix;
    s.gps.lat_e7 = 475192000; s.gps.lon_e7 = -85411000; s.gps_ok = s.home_ok = s.baro_ok = true;
    s.baro_alt_m = -1.25f; s.heading_deg = 271.5f; s.home_dist_m = 123.4f; s.home_bearing_deg = 90.0f;
    FILE *fp = sample_file("nav_sample.bin");
    if (fp) {
        logrec_header_t h;
        logrec_data_t dr;
        memset(&h, 0, sizeof(h)); memset(&dr, 0, sizeof(dr));
        uint8_t rec[LOGREC_SIZE];
        logrec_encode_header(&h, rec); fwrite(rec, 1, sizeof(rec), fp);
        logrec_encode_data(&dr, rec);  fwrite(rec, 1, sizeof(rec), fp);
        logrec_encode_nav(&s, 1000, rec); CHECK(logrec_crc_ok(rec)); fwrite(rec, 1, sizeof(rec), fp);
        const logrec_alt_t al = { .t_us = 1000u, .mode = ALT_LAND, .valid = true, .h = 3.21f, .v = -0.55f, .v_sp = -0.5f,
                                  .baro = 3.3f, .acc_bias = 0.123f, .throttle_cmd = 0.345f, .hover = 0.36f, .land_s = 0.25f };
        logrec_encode_alt(&al, rec); CHECK(logrec_crc_ok(rec)); fwrite(rec, 1, sizeof(rec), fp);
        fclose(fp);
    }
}

/* ---------- Barometer BMP280 ---------- */

static void test_bmp280(void)
{
    printf("BMP280 (Rechenbeispiel aus dem Bosch-Datenblatt)\n");
    const int v[12] = { 27504, 26435, -1000, 36477, -10685, 3024, 2855, 140, -7, 15500, -14600, 6000 };
    uint8_t b[BMP280_CALIB_LEN];
    for (int k = 0; k < 12; k++) { b[2 * k] = (uint8_t)(v[k] & 0xFF); b[2 * k + 1] = (uint8_t)((v[k] >> 8) & 0xFF); }
    bmp280_calib_t c;
    bmp280_parse_calib(b, &c);
    CHECK(c.t1 == 27504 && c.t3 == -1000 && c.p1 == 36477 && c.p9 == 6000);
    const uint32_t p = 415148, t = 519888;
    const uint8_t r[6] = { (uint8_t)(p >> 12), (uint8_t)(p >> 4), (uint8_t)(p << 4),
                           (uint8_t)(t >> 12), (uint8_t)(t >> 4), (uint8_t)(t << 4) };
    float pa, temp;
    bmp280_compensate(&c, r, &pa, &temp);
    CHECK_NEAR(temp, 25.08, 0.011);
    CHECK_NEAR(pa, 100653.27, 1.0);
}

/* ---------- Hoehe halten, Safe Landing ---------- */

#define ALT_TEST_HOLD 8
#define ALT_TEST_LAND 9

static uint16_t us_ch(float us) { return (uint16_t)((us - 1500.0f) / 0.625f + 992.0f); }

/* n Zyklen; Barometer mit 20 Hz auf Hoehe *h, falls h != NULL */
static void alt_run(flight_t *f, flight_input_t *in, int n, const float *h)
{
    for (int k = 0; k < n; k++) {
        if (h && k % 50 == 0) { in->baro_alt_m = *h; in->baro_count++; }
        flight_step(f, in);
    }
}

static void alt_setup(flight_t *f, flight_input_t *in, const float *h, bool enabled)
{
    flight_config_t c;
    flight_default_config(&c);
    if (enabled) { c.alt.hold_ch = ALT_TEST_HOLD; c.alt.land_ch = ALT_TEST_LAND; }
    flight_init(f, &c);
    memset(in, 0, sizeof(*in));
    in->acc_g[2] = 1.0f;
    in->rc_valid = true;
    for (unsigned i = 0; i < CRSF_NUM_CHANNELS; i++) in->channels[i] = 992;
    in->channels[CH_THROTTLE] = CRSF_CHANNEL_MIN;
    in->channels[CH_ARM] = in->channels[ALT_TEST_HOLD - 1] = in->channels[ALT_TEST_LAND - 1] = us_ch(1000);
    alt_run(f, in, 3000, h);
    in->channels[CH_ARM] = us_ch(2000);
    alt_run(f, in, 10, h);
}

static uint16_t thr_ch(float t) { return (uint16_t)(CRSF_CHANNEL_MIN + t * (CRSF_CHANNEL_MAX - CRSF_CHANNEL_MIN) + 0.5f); }

static void test_altitude(void)
{
    printf("Hoehe halten und Safe Landing\n");
    static flight_t f;
    flight_input_t in;
    const float h = 5.0f;

    /* Schaetzer: Nullpunktfehler des Beschleunigungssensors wird gelernt */
    alt_est_t e;
    alt_est_init(&e);
    for (int k = 0; k < 20000; k++) {
        alt_est_predict(&e, 0.3f, 0.001f);
        if (k % 50 == 0) alt_est_correct(&e, 2.0f);
    }
    CHECK(e.valid);
    CHECK_NEAR(e.h, 2.0, 0.05); CHECK_NEAR(e.v, 0.0, 0.05); CHECK_NEAR(e.b, 0.3, 0.03);
    alt_est_correct(&e, NAN);
    CHECK(isfinite(e.h));
    for (int k = 0; k < 400; k++) alt_est_predict(&e, 0.0f, 0.001f);
    CHECK(!e.valid && !e.init);                       /* Barometer weg -> nicht mehr brauchbar */

    /* Ab Werk aus: die Schalterkanaele bewirken nichts */
    alt_setup(&f, &in, &h, false);
    CHECK(f.armed);
    in.channels[CH_THROTTLE] = thr_ch(0.36f);
    in.channels[ALT_TEST_HOLD - 1] = in.channels[ALT_TEST_LAND - 1] = us_ch(2000);
    alt_run(&f, &in, 500, &h);
    CHECK(f.alt.mode == ALT_OFF && f.throttle_cmd == f.throttle && f.mode == MODE_RATE);

    /* Hoehe halten: ein -> Angle-Mode, Gas bleibt; aus -> Stick gilt wieder */
    alt_setup(&f, &in, &h, true);
    in.channels[CH_THROTTLE] = thr_ch(0.36f);
    alt_run(&f, &in, 3000, &h);
    in.channels[ALT_TEST_HOLD - 1] = us_ch(2000);
    alt_run(&f, &in, 200, &h);
    CHECK(f.alt.mode == ALT_HOLD && f.mode == MODE_ANGLE);
    CHECK_NEAR(f.throttle_cmd, 0.36, 0.03);
    in.channels[ALT_TEST_HOLD - 1] = us_ch(1000);
    in.channels[CH_THROTTLE] = thr_ch(0.30f);
    alt_run(&f, &in, 700, &h);
    CHECK(f.alt.mode == ALT_OFF);
    CHECK_NEAR(f.throttle_cmd, 0.30, 0.002);

    /* Barometer faellt beim Halten aus -> Pilot, und nicht von selbst wieder ein */
    in.channels[ALT_TEST_HOLD - 1] = us_ch(2000);
    alt_run(&f, &in, 200, &h);
    CHECK(f.alt.mode == ALT_HOLD);
    alt_run(&f, &in, 400, NULL);
    CHECK(f.alt.mode == ALT_OFF && f.armed);
    alt_run(&f, &in, 4000, &h);
    CHECK(f.alt.mode == ALT_OFF);

    /* Schalter schon vor dem Start ein -> schaltet sich im Flug nicht von selbst ein */
    alt_setup(&f, &in, &h, true);
    in.channels[ALT_TEST_HOLD - 1] = us_ch(2000);
    alt_run(&f, &in, 100, &h);
    in.channels[CH_THROTTLE] = thr_ch(0.36f);
    const float ground = 0.0f;
    alt_setup(&f, &in, &ground, true);
    in.channels[ALT_TEST_HOLD - 1] = us_ch(2000);
    alt_run(&f, &in, 100, &ground);
    in.channels[CH_THROTTLE] = thr_ch(0.36f);
    alt_run(&f, &in, 3000, &h);
    CHECK(f.alt.mode == ALT_OFF);

    /* Landung: Sticks voll ausgeschlagen -> trotzdem waagrecht, erst nach dem Loslassen wieder steuerbar */
    alt_setup(&f, &in, &h, true);
    in.channels[CH_THROTTLE] = thr_ch(0.36f);
    alt_run(&f, &in, 3000, &h);
    in.channels[CH_ROLL] = CRSF_CHANNEL_MAX;
    in.channels[ALT_TEST_LAND - 1] = us_ch(2000);
    alt_run(&f, &in, 100, &h);
    CHECK(f.alt.mode == ALT_LAND);
    CHECK_NEAR(f.setpoint[AXIS_ROLL], -5.0f * f.attitude_deg[0], 0.5);
    in.channels[CH_ROLL] = 992;
    alt_run(&f, &in, 200, &h);
    in.channels[CH_ROLL] = CRSF_CHANNEL_MAX;
    alt_run(&f, &in, 200, &h);
    CHECK_NEAR(f.setpoint[AXIS_ROLL] + 5.0f * f.attitude_deg[0], 5.0 * 15.0, 1.5);   /* hoechstens 15 Grad */
    in.channels[CH_ROLL] = 992;
    /* "sinkt nicht, beschleunigt nicht, Gas sinkt": Boden -> Motoren aus, Neustart nur nach Schalter aus/ein */
    alt_run(&f, &in, 12000, &h);
    CHECK(!f.armed);
    CHECK(f.dshot[0] == 0 && f.dshot[3] == 0);
    alt_run(&f, &in, 2000, &h);
    CHECK(!f.armed && (f.arm_block & ARM_BLOCK_LAND));

    /* Arm-Schalter aus stoppt immer sofort, Funkverlust nur mit land_failsafe = 0 */
    for (int k = 0; k < 2; k++) {
        alt_setup(&f, &in, &h, true);
        f.cfg.alt.land_failsafe = 0.0f;
        in.channels[CH_THROTTLE] = thr_ch(0.36f);
        alt_run(&f, &in, 3000, &h);
        in.channels[ALT_TEST_LAND - 1] = us_ch(2000);
        alt_run(&f, &in, 100, &h);
        CHECK(f.armed && f.alt.mode == ALT_LAND);
        if (k == 0) in.channels[CH_ARM] = us_ch(1000); else in.rc_valid = false;
        alt_run(&f, &in, 1, &h);
        CHECK(!f.armed && f.dshot[0] == 0 && f.alt.mode == ALT_OFF);
    }

    /* Abbruch: Hoehe halten, bis der Gasstick passt; mit Halte-Schalter direkt weiter halten */
    for (int k = 0; k < 2; k++) {
        alt_setup(&f, &in, &h, true);
        in.channels[CH_THROTTLE] = thr_ch(0.36f);
        alt_run(&f, &in, 3000, &h);
        in.channels[ALT_TEST_LAND - 1] = us_ch(2000);
        alt_run(&f, &in, 100, &h);
        in.channels[CH_THROTTLE] = thr_ch(0.0f);
        if (k) in.channels[ALT_TEST_HOLD - 1] = us_ch(2000);
        in.channels[ALT_TEST_LAND - 1] = us_ch(1000);
        alt_run(&f, &in, 1000, &h);
        CHECK(f.armed && f.alt.mode == (k ? ALT_HOLD : ALT_RESUME) && f.throttle_cmd > 0.25f);
        if (k) continue;
        in.channels[CH_THROTTLE] = thr_ch(f.alt.i_thr);
        alt_run(&f, &in, 700, &h);
        CHECK(f.alt.mode == ALT_OFF && f.throttle_cmd == f.throttle);
    }

    /* Funkverlust: laufende Landung wird fertig gemacht, danach Motoren aus und gesperrt */
    alt_setup(&f, &in, &h, true);
    in.channels[CH_THROTTLE] = thr_ch(0.36f);
    alt_run(&f, &in, 3000, &h);
    in.channels[ALT_TEST_LAND - 1] = us_ch(2000);
    alt_run(&f, &in, 100, &h);
    in.rc_valid = false;
    alt_run(&f, &in, 100, &h);
    CHECK(f.armed && f.failsafe && f.alt.mode == ALT_LAND && f.throttle_cmd > 0.2f);
    CHECK_NEAR(f.setpoint[AXIS_ROLL], -5.0f * f.attitude_deg[0], 0.5);
    /* Funk kommt zurueck: Arm-Schalter wirkt wieder */
    in.rc_valid = true;
    alt_run(&f, &in, 100, &h);
    CHECK(f.armed && f.alt.mode == ALT_LAND);
    in.rc_valid = false;
    alt_run(&f, &in, 12000, &h);
    CHECK(!f.armed && f.dshot[0] == 0);
    in.rc_valid = true;
    alt_run(&f, &in, 100, &h);
    CHECK(!f.armed);                                  /* nicht von selbst wieder armen */

    /* Funk und Barometer weg: Zeitgrenze (10 s + 2 s pro Meter) statt endlos laufender Motoren */
    alt_setup(&f, &in, &h, true);
    in.channels[CH_THROTTLE] = thr_ch(0.36f);
    alt_run(&f, &in, 3000, &h);
    in.channels[ALT_TEST_LAND - 1] = us_ch(2000);
    alt_run(&f, &in, 100, &h);
    in.rc_valid = false;
    alt_run(&f, &in, 5000, NULL);
    CHECK(f.armed && f.alt.mode == ALT_LAND_BLIND);
    alt_run(&f, &in, 18000, NULL);
    CHECK(!f.armed);

    /* Funkverlust ohne Landung (normaler Flug, Hoehe halten): wie bisher sofort aus */
    for (int k = 0; k < 2; k++) {
        alt_setup(&f, &in, &h, true);
        in.channels[CH_THROTTLE] = thr_ch(0.36f);
        alt_run(&f, &in, 3000, &h);
        if (k) in.channels[ALT_TEST_HOLD - 1] = us_ch(2000);
        alt_run(&f, &in, 100, &h);
        CHECK(f.armed && f.alt.mode == (k ? ALT_HOLD : ALT_OFF));
        in.rc_valid = false;
        alt_run(&f, &in, 1, &h);
        CHECK(!f.armed && f.dshot[0] == 0);
    }

    /* Landung ohne Barometer: nur waagrecht, Gas bleibt beim Piloten */
    alt_setup(&f, &in, NULL, true);
    in.channels[CH_THROTTLE] = thr_ch(0.40f);
    alt_run(&f, &in, 1000, NULL);
    in.channels[ALT_TEST_LAND - 1] = us_ch(2000);
    alt_run(&f, &in, 3000, NULL);
    CHECK(f.armed && f.alt.mode == ALT_LAND_LEVEL && f.mode == MODE_ANGLE);
    CHECK_NEAR(f.throttle_cmd, 0.40, 0.002);

    /* Propellerwind am Boden (Logs vom 26.12.2026): Barometer bis -12 m. Vor dem Abheben bleibt die Hoehe 0 */
    const float zero = 0.0f, wash = -10.0f, up = 1.5f;
    alt_setup(&f, &in, &zero, true);
    in.channels[CH_THROTTLE] = thr_ch(0.25f);
    alt_run(&f, &in, 3000, &wash);
    CHECK(f.alt_est.on_ground && f.alt_est.valid && f.alt_est.h == 0.0f && f.alt_est.v == 0.0f);
    in.channels[ALT_TEST_HOLD - 1] = us_ch(2000);
    alt_run(&f, &in, 100, &wash);
    CHECK(f.alt.mode == ALT_OFF);                     /* am Boden kein "Hoehe halten" */
    in.channels[ALT_TEST_HOLD - 1] = us_ch(1000);
    in.channels[CH_THROTTLE] = thr_ch(0.36f);
    alt_run(&f, &in, 1500, &up);
    CHECK(!f.alt_est.on_ground);
    CHECK_NEAR(f.alt_est.h, 1.5, 0.3); CHECK_NEAR(f.alt_est.v, 0.0, 0.3);
    /* Landung: Barometer springt auf -10 m -> kein Gasstoss, Gas nie ueber dem Schwebegas, dann aus */
    alt_run(&f, &in, 1500, &up);
    in.channels[ALT_TEST_LAND - 1] = us_ch(2000);
    alt_run(&f, &in, 300, &up);
    CHECK(f.alt.mode == ALT_LAND && !f.alt.near_ground);
    float thr_max = 0.0f, v_min = 0.0f;
    int steps = 0;
    while (f.armed && steps < 8000) {
        alt_run(&f, &in, 1, (steps++ % 50 == 0) ? &wash : NULL);
        thr_max = maxf(thr_max, f.throttle_cmd); v_min = minf(v_min, f.alt_est.v);
        if (steps == 200) CHECK(f.alt.near_ground);
    }
    CHECK(thr_max < 0.37f && v_min > -0.6f);
    CHECK(!f.armed && steps < 5000);

    /* Einzelner Sprung in der Luft: Hoehe halten merkt nichts; bleibt er, gilt nach 1.5 s die neue Hoehe ohne Gasstoss */
    alt_setup(&f, &in, &h, true);
    in.channels[CH_THROTTLE] = thr_ch(0.36f);
    alt_run(&f, &in, 3000, &h);
    in.channels[ALT_TEST_HOLD - 1] = us_ch(2000);
    alt_run(&f, &in, 500, &h);
    alt_run(&f, &in, 4000, &up);
    CHECK(f.alt.mode == ALT_HOLD && !f.alt_est.gated);
    CHECK_NEAR(f.alt_est.h, 1.5, 0.3); CHECK_NEAR(f.alt.target_h, 1.5, 0.3); CHECK_NEAR(f.throttle_cmd, 0.36, 0.03);

    /* Aufzeichnung */
    const logrec_alt_t a = { .acc_up = -1.5f, .state = 0x0Au, .t_us = 1234567u, .mode = ALT_LAND, .valid = true, .h = 3.21f, .v = -0.55f, .v_sp = -0.5f,
                             .baro = 3.3f, .acc_bias = 0.123f, .throttle_cmd = 0.345f, .hover = 0.36f, .land_s = 0.25f };
    uint8_t rec[LOGREC_SIZE];
    logrec_encode_alt(&a, rec);
    CHECK(logrec_crc_ok(rec) && rec[0] == LOGREC_TYPE_ALT && rec[1] == (0x80u | ALT_LAND));
    CHECK((int16_t)(rec[8] | (rec[9] << 8)) == -55);
    CHECK((int16_t)(rec[22] | (rec[23] << 8)) == -150 && rec[24] == 0x8Au);
}

int main(int argc, char **argv)
{
    if (argc > 1) {
        strncpy(sample_dir, argv[1], sizeof(sample_dir) - 1);
        char *slash = strrchr(sample_dir, '/');
        if (slash) *slash = 0; else strcpy(sample_dir, ".");
    }
    test_crsf();
    test_dshot();
    test_pid();
    test_filters_rates();
    test_mixer();
    test_mahony();
    test_flight();
    test_flight_features();
    test_arm_block_and_outputs();
    test_switches();
    test_telemetry();
    test_params();
    test_ubx();
    test_nav();
    test_compass();
    test_dshot_dir();
    test_bmp280();
    test_altitude();
    test_logrec(argc > 1 ? argv[1] : NULL);
    test_blackbox();
    printf("\n%d Pruefungen, %d Fehler\n", checks, failures);
    return failures ? 1 : 0;
}
