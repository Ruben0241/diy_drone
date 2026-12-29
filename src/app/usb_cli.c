/*
 * usb_cli.c - Befehlszeile ueber USB (virtueller COM-Port)
 *
 * Befehle (eine Zeile, Enter):
 *   help            Liste der Befehle
 *   info            Firmware, Takt, Flash-Belegung, Zustand
 *   status          eine Zeile mit Lage, Gyro, Sticks, Akku
 *   live            status 20x pro Sekunde, beliebige Taste beendet
 *   dump            Flugdaten herunterladen: "DUMP <n>\r\n", n Byte binaer, "\r\nOK\r\n"
 *   erase           beschriebenen Bereich loeschen (Fortschritt in %)
 *   erase all       ganzen Flash loeschen (bis 200 s)
 *   dfu             Neustart in den Bootloader (zum Flashen)
 *   reboot          Neustart
 *   get [anfang]    Einstellungen anzeigen (optional nur Namen mit diesem Anfang)
 *   set name wert   Einstellung aendern (sofort wirksam, disarmed)
 *   save            Einstellungen im Flash speichern
 *   diff            nur Abweichungen vom Standard anzeigen (fuer die Dokumentation)
 *   defaults        alle Einstellungen auf Standard (erst mit save dauerhaft)
 *   motor n prozent [ms]   Motortest ohne Propeller: n = 1..4 oder all, max. 40 %, Standard 3 s
 *   motors a b c d [ms]    alle vier Motoren gleichzeitig (Prozent), fuer den Configurator
 *   motor stop      Motortest beenden
 *   acccal          Beschleunigungssensor kalibrieren (waagrecht und still hinstellen)
 *   gyrocal         Gyro neu kalibrieren (1 s still halten)
 *   nav             GPS, Kompass, Barometer, Startpunkt anzeigen
 *   magcal          Kompass kalibrieren: Drohne 30 s langsam in alle Richtungen drehen
 *   magalign        Einbaurichtung des Kompasses bestimmen (nach magcal): waagrecht, Nase nach Norden
 *   i2cscan         Adressen an den I2C-Anschluessen (SCL/SDA, T3/R3) suchen
 *   motor_dir n 1|2 Drehrichtung von Motor n im ESC umstellen und dort speichern (Akku an, ohne Propeller)
 *
 * Fuer den Configurator (tools/configurator), maschinenlesbar:
 *   version         "$V,fw=<git>,proto=1,board=GEPRCF722,params=<anzahl>"
 *   params          alle Einstellungen "$P,name,wert,min,max,nachkommastellen,standard"
 *   stream hz       Live-Daten "$H,..." (Feldnamen) und danach hz-mal pro Sekunde "$T,..."
 *                   (src/core/telemetry.h), 0 = aus. Endet auch, wenn USB getrennt wird.
 *   echo text       gibt text zurueck (Ende einer Antwort erkennen)
 *
 * Wird USB getrennt, stoppt ein laufender Motortest sofort.
 *
 * dump/erase/dfu/reboot sind nur moeglich, wenn nicht gearmt. Waehrend dump
 * und erase ist das Armen gesperrt. Das Gegenstueck am PC: tools/fc_cli.py
 */
#include <math.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "tusb.h"

#include "app_shared.h"
#include "navsensors.h"
#include "board.h"
#include "flash_w25q.h"
#include "params.h"
#include "system.h"
#include "telemetry.h"

/* ---------- USB-Hardware ---------- */

void OTG_FS_IRQHandler(void)
{
    tusb_int_handler(0, true);
}

static void usb_hw_init(void)
{
    gpio_config(GPIOA, 11, GPIO_AF, 10, GPIO_NOPULL, true);   /* DM */
    gpio_config(GPIOA, 12, GPIO_AF, 10, GPIO_NOPULL, true);   /* DP */
    RCC->AHB2ENR |= RCC_AHB2ENR_OTGFSEN;
    (void)RCC->AHB2ENR;
    /* VBUS-Erkennung aus: PA9 ist auf diesem Board UART1 TX */
    USB_OTG_FS->GCCFG &= ~USB_OTG_GCCFG_VBDEN;
    USB_OTG_FS->GOTGCTL |= USB_OTG_GOTGCTL_BVALOEN | USB_OTG_GOTGCTL_BVALOVAL;
    NVIC_SetPriority(OTG_FS_IRQn, 8);   /* >= configMAX_SYSCALL_INTERRUPT_PRIORITY */
}

static void usb_device_task(void *arg)
{
    (void)arg;
    usb_hw_init();
    const tusb_rhport_init_t init = { .role = TUSB_ROLE_DEVICE, .speed = TUSB_SPEED_FULL };
    tusb_init(0, &init);
    for (;;) {
        tud_task();     /* blockiert, bis ein USB-Ereignis anliegt */
    }
}

/* ---------- Ausgabe ---------- */

static char out[192];
static uint32_t out_len;

static bool write_raw(const void *data, uint32_t len)
{
    const uint8_t *p = data;
    while (len) {
        if (!tud_cdc_connected()) return false;
        uint32_t n = tud_cdc_write_available();
        if (n == 0) {
            tud_cdc_write_flush();
            vTaskDelay(1);
            continue;
        }
        if (n > len) n = len;
        tud_cdc_write(p, n);
        p += n;
        len -= n;
    }
    return true;
}

static void o_str(const char *s)
{
    while (*s && out_len < sizeof(out) - 3) out[out_len++] = *s++;
}

static void o_u32(uint32_t v)
{
    char tmp[11];
    int i = 0;
    do { tmp[i++] = (char)('0' + v % 10u); v /= 10u; } while (v && i < 10);
    while (i--) { if (out_len < sizeof(out) - 3) out[out_len++] = tmp[i]; }
}

static void o_i32(int32_t v)
{
    if (v < 0) { o_str("-"); o_u32((uint32_t)(-(v + 1)) + 1u); }
    else o_u32((uint32_t)v);
}

static void o_fix(float v, int decimals)
{
    int32_t scale = 1;
    for (int i = 0; i < decimals; i++) scale *= 10;
    const float r = v * (float)scale + (v >= 0.0f ? 0.5f : -0.5f);
    int32_t x = (r > 2.0e9f) ? 2000000000 : (r < -2.0e9f) ? -2000000000 : (int32_t)r;
    if (x < 0) { o_str("-"); x = -x; }
    o_u32((uint32_t)(x / scale));
    if (decimals) {
        o_str(".");
        int32_t frac = x % scale;
        for (int32_t d = scale / 10; d > 0; d /= 10) {
            const char c[2] = { (char)('0' + (frac / d) % 10), 0 };
            o_str(c);
        }
    }
}

static void o_hex(uint32_t v, int digits)
{
    static const char hex[] = "0123456789ABCDEF";
    for (int i = digits - 1; i >= 0; i--) {
        const char c[2] = { hex[(v >> (4 * i)) & 0xF], 0 };
        o_str(c);
    }
}

static void o_line(void)
{
    out[out_len++] = '\r';
    out[out_len++] = '\n';
    write_raw(out, out_len);
    tud_cdc_write_flush();
    out_len = 0;
}

static void say(const char *s)
{
    o_str(s);
    o_line();
}

/* ---------- Befehle ---------- */

static void cmd_help(void)
{
    say("Befehle: help, info, status, live, dump, erase, erase all, dfu, reboot,");
    say("         get [anfang], set name wert, save, diff, defaults, motor n % [ms], motors a b c d [ms],");
    say("         motor stop, motor_dir n 1|2, acccal, gyrocal, nav, magcal, magalign, i2cscan, version, params, stream hz, echo text");
}

/* ---------- Einstellungen ---------- */

static flight_config_t cfg_edit;
static bool cfg_edit_ok;

static void cfg_edit_init(void)
{
    if (!cfg_edit_ok) {
        cfg_edit = g_flight.cfg;
        cfg_edit_ok = true;
    }
}

static void push_config(void)
{
    for (int i = 0; i < 100 && g_cfg_new_pending; i++) vTaskDelay(1);
    g_cfg_new = cfg_edit;
    __DMB();
    g_cfg_new_pending = true;
}

static void print_param(const flight_config_t *c, int i)
{
    char buf[64];
    params_format(c, i, buf, sizeof(buf));
    say(buf);
}

static void cmd_get(const char *prefix)
{
    cfg_edit_init();
    const size_t n = strlen(prefix);
    for (int i = 0; i < params_count(); i++) {
        if (n == 0 || strncmp(params_def(i)->name, prefix, n) == 0) print_param(&cfg_edit, i);
    }
}

static void cmd_diff(void)
{
    cfg_edit_init();
    flight_config_t def;
    flight_default_config(&def);
    say("# Abweichungen vom Standard");
    for (int i = 0; i < params_count(); i++) {
        const float a = params_get(&cfg_edit, i), b = params_get(&def, i);
        if (a - b > 1e-5f || b - a > 1e-5f) {
            char buf[64];
            params_format(&cfg_edit, i, buf, sizeof(buf));
            o_str("set "); o_str(buf); o_line();
        }
    }
}

static bool refuse_if_armed(void);

static void cmd_set(char *args)
{
    if (refuse_if_armed()) return;
    cfg_edit_init();
    char *name = args;
    while (*name == ' ') name++;
    char *val = strchr(name, ' ');
    if (!val) { say("ERR Aufruf: set name wert"); return; }
    *val++ = 0;
    char *eq = strchr(name, '=');   /* auch "set name=wert" */
    if (eq) { *eq = 0; val = eq + 1; }
    while (*val == ' ' || *val == '=') val++;
    if (!params_set(&cfg_edit, name, val)) {
        const int i = params_find(name);
        if (i < 0) { o_str("ERR unbekannt: "); o_str(name); o_line(); return; }
        const param_def_t *d = params_def(i);
        o_str("ERR Bereich "); o_fix(d->min, d->decimals); o_str(" .. "); o_fix(d->max, d->decimals);
        o_line();
        return;
    }
    push_config();
    print_param(&cfg_edit, params_find(name));
    say("OK (dauerhaft erst mit save)");
}

static void cmd_save(void)
{
    if (refuse_if_armed()) return;
    cfg_edit_init();
    g_cli_busy = true;
    xSemaphoreTake(g_flash_mutex, portMAX_DELAY);
    const bool ok = config_store_save(&cfg_edit);
    xSemaphoreGive(g_flash_mutex);
    g_cli_busy = false;
    say(ok ? "OK gespeichert" : "ERR speichern fehlgeschlagen");
}

static void cmd_defaults(void)
{
    if (refuse_if_armed()) return;
    flight_default_config(&cfg_edit);
    cfg_edit.loop_hz = g_flight.cfg.loop_hz;
    cfg_edit_ok = true;
    push_config();
    say("OK Standardwerte aktiv (dauerhaft erst mit save)");
}

/* ---------- Motortest und ACC-Kalibrierung ---------- */

#define MOTOR_TEST_MAX_PCT  40.0f
#define MOTOR_TEST_DEF_MS   3000u
#define MOTOR_TEST_MAX_MS   5000u

static void motor_test_stop(void)
{
    for (int m = 0; m < 4; m++) g_motor_test_value[m] = 0.0f;
    g_motor_test_until_ms = xTaskGetTickCount();
}

/* naechstes Wort als Zahl lesen; Rueckgabe Zeiger dahinter oder NULL */
static char *next_number(char *p, float *v)
{
    while (*p == ' ') p++;
    if (!*p) return NULL;
    char *end = p;
    while (*end && *end != ' ') end++;
    const char save = *end;
    *end = 0;
    const bool ok = params_parse_float(p, v);
    *end = save;
    return ok ? end : NULL;
}

static bool parse_duration(char *p, uint32_t *ms)
{
    float v;
    while (*p == ' ') p++;
    if (!*p) { *ms = MOTOR_TEST_DEF_MS; return true; }
    if (!next_number(p, &v) || v < 50.0f || v > (float)MOTOR_TEST_MAX_MS) return false;
    *ms = (uint32_t)v;
    return true;
}

static void cmd_motor(char *args)
{
    if (refuse_if_armed()) return;
    while (*args == ' ') args++;
    if (strncmp(args, "stop", 4) == 0) {
        motor_test_stop();
        say("OK");
        return;
    }
    int sel = -1;
    float n, p;
    char *rest;
    if (strncmp(args, "all", 3) == 0) {
        rest = args + 3;
    } else {
        rest = next_number(args, &n);
        if (!rest || n < 1.0f || n > 4.0f || n != (float)(int)n) { say("ERR Motor 1-4 oder all"); return; }
        sel = (int)n - 1;
    }
    rest = next_number(rest, &p);
    uint32_t ms;
    if (!rest || p < 0.0f || p > MOTOR_TEST_MAX_PCT || !parse_duration(rest, &ms)) {
        say("ERR Aufruf: motor <1-4|all> <0-40> [ms]  (ohne Propeller!)");
        return;
    }
    for (int m = 0; m < 4; m++) g_motor_test_value[m] = (sel < 0 || sel == m) ? p / 100.0f : 0.0f;
    g_motor_test_until_ms = xTaskGetTickCount() + ms;
    say("OK (ohne Propeller!)");
}

static void cmd_motors(char *args)
{
    if (refuse_if_armed()) return;
    float v[4];
    char *p = args;
    for (int m = 0; m < 4; m++) {
        p = p ? next_number(p, &v[m]) : NULL;
        if (!p || v[m] < 0.0f || v[m] > MOTOR_TEST_MAX_PCT) {
            say("ERR Aufruf: motors <0-40> <0-40> <0-40> <0-40> [ms]  (ohne Propeller!)");
            return;
        }
    }
    uint32_t ms;
    if (!parse_duration(p, &ms)) { say("ERR Dauer 50-5000 ms"); return; }
    for (int m = 0; m < 4; m++) g_motor_test_value[m] = v[m] / 100.0f;
    g_motor_test_until_ms = xTaskGetTickCount() + ms;
    say("OK");
}

/* n = Motor wie bei "motor n": M1..M4 der Flugsteuerung, motorN_out bestimmt den Ausgang */
static void cmd_motor_dir(char *args)
{
    if (refuse_if_armed()) return;
    float n, d;
    char *p = next_number(args, &n);
    p = p ? next_number(p, &d) : NULL;
    if (!p || n < 1.0f || n > 4.0f || n != (float)(int)n || (d != 1.0f && d != 2.0f)) {
        say("ERR Aufruf: motor_dir <1-4> <1|2>  (ohne Propeller, Akku an)");
        return;
    }
    if (!flight_motor_map_valid(&g_flight.cfg)) { say("ERR motorN_out ungueltig"); return; }
    if (g_vbat_volts < 5.0f) { say("ERR Akku fehlt: der ESC hat keinen Strom"); return; }
    motor_test_stop();
    g_cli_busy = true;                         /* Armen gesperrt */
    vTaskDelay(pdMS_TO_TICKS(500));            /* Motor steht sicher still */
    g_motor_dir_state = MOTOR_DIR_IDLE;
    const int out = (int)g_flight.cfg.motor_out[(int)n - 1] - 1;
    __DMB();
    g_motor_dir_request = (uint8_t)(((unsigned)out << 4) | (unsigned)d);
    for (int i = 0; i < 100 && g_motor_dir_state == MOTOR_DIR_IDLE; i++) vTaskDelay(pdMS_TO_TICKS(10));
    const motor_dir_state_t st = g_motor_dir_state;
    g_motor_dir_request = 0;
    g_cli_busy = false;
    if (st != MOTOR_DIR_DONE) { say("ERR abgebrochen, nochmals"); return; }
    say("OK gesendet. Der ESC meldet nichts zurueck: Drehrichtung mit \"motor n 8\" pruefen");
}

static void cmd_gyrocal(void)
{
    if (refuse_if_armed()) return;
    g_gyro_cal_request = true;
    say("Gyro-Kalibrierung: Drohne still halten ...");
    for (int i = 0; i < 40; i++) {
        vTaskDelay(pdMS_TO_TICKS(100));
        if (!g_gyro_cal_request && g_flight.calibrated) { say("OK"); return; }
    }
    say("ERR Kalibrierung nicht abgeschlossen (bewegt?)");
}

/* ---------- Configurator: Version, Parameterliste, Live-Daten ---------- */

static uint32_t stream_period_ms;     /* 0 = aus */
static TickType_t stream_next;

static void cmd_version(void)
{
    o_str("$V,fw="); o_hex(FW_GIT_HASH, 8);
    o_str(",proto=1,board=GEPRCF722,params="); o_u32((uint32_t)params_count());
    o_line();
}

static void cmd_params(void)
{
    cfg_edit_init();
    flight_config_t def;
    flight_default_config(&def);
    char buf[112];
    for (int i = 0; i < params_count(); i++) {
        const int n = params_format_machine(&cfg_edit, &def, i, buf, sizeof(buf) - 2);
        buf[n] = '\r'; buf[n + 1] = '\n';
        if (!write_raw(buf, (uint32_t)n + 2u)) return;
    }
    tud_cdc_write_flush();
}

static void send_tlm_header(void)
{
    char buf[400];
    const int n = tlm_format_header(buf, sizeof(buf) - 2);
    buf[n] = '\r'; buf[n + 1] = '\n';
    write_raw(buf, (uint32_t)n + 2u);
    tud_cdc_write_flush();
}

static void send_tlm(void)
{
    const flight_t *f = &g_flight;
    tlm_t t;
    memset(&t, 0, sizeof(t));
    t.t_ms = xTaskGetTickCount();
    t.armed = f->armed;
    t.failsafe = f->failsafe;
    t.mode = (uint8_t)f->mode;
    t.airmode = f->airmode_active;
    t.calibrated = f->calibrated;
    t.motor_test = !f->armed && (int32_t)(g_motor_test_until_ms - t.t_ms) > 0;
    t.arm_block = (uint16_t)(f->arm_block | (g_gyro_ok ? 0u : (unsigned)ARM_BLOCK_GYRO_FAIL));
    for (int a = 0; a < 3; a++) {
        t.att_deg[a] = f->attitude_deg[a];
        t.gyro_dps[a] = f->gyro_f[a];
        t.acc_g[a] = f->acc_f[a];
        t.setpoint_dps[a] = f->setpoint[a];
    }
    t.throttle = f->throttle;
    for (int m = 0; m < 4; m++) { t.motor[m] = f->dshot[m]; t.out[m] = g_motor_out[m]; }
    for (int c = 0; c < 8; c++) t.rc[c] = g_rc_channels[c];
    t.link_quality = g_link_quality;
    t.vbat_v = g_vbat_volts;
    t.loop_avg_x10 = g_loop_us_avg_x10;
    t.loop_max_us = g_loop_us_max;
    t.rx_uart = g_rx_uart;
    t.rx_frames = g_rc_frames;
    t.rx_crc_errors = g_rc_crc_errors;
    char buf[400];
    const int n = tlm_format(&t, buf, sizeof(buf) - 2);
    buf[n] = '\r'; buf[n + 1] = '\n';
    write_raw(buf, (uint32_t)n + 2u);
    tud_cdc_write_flush();
}

static void cmd_stream(char *args)
{
    float hz;
    if (!next_number(args, &hz) || hz < 0.0f || hz > 100.0f) { say("ERR Aufruf: stream <0-100>"); return; }
    if (hz < 0.5f) { stream_period_ms = 0; say("OK"); return; }
    stream_period_ms = (uint32_t)(1000.0f / hz + 0.5f);
    if (stream_period_ms < 10u) stream_period_ms = 10u;
    send_tlm_header();
    stream_next = xTaskGetTickCount();
}

static void cmd_acccal(void)
{
    if (refuse_if_armed()) return;
    cfg_edit_init();
    g_acc_cal_request = true;
    say("ACC-Kalibrierung: Drohne waagrecht und still halten ...");
    for (int i = 0; i < 40; i++) {
        vTaskDelay(pdMS_TO_TICKS(100));
        if (!g_acc_cal_request && g_flight.acc_cal_done) {
            for (int k = 0; k < 3; k++) cfg_edit.acc_bias[k] = g_flight.cfg.acc_bias[k];
            o_str("acc_bias x="); o_fix(cfg_edit.acc_bias[0], 4);
            o_str(" y="); o_fix(cfg_edit.acc_bias[1], 4);
            o_str(" z="); o_fix(cfg_edit.acc_bias[2], 4); o_line();
            say("OK (dauerhaft erst mit save)");
            return;
        }
    }
    say("ERR Kalibrierung nicht abgeschlossen (bewegt?)");
}

static void cmd_info(void)
{
    o_str("fw "); o_hex(FW_GIT_HASH, 8); o_line();
    o_str("clock "); o_str(system_clock_is_hse() ? "HSE 8MHz" : "HSI (Quarz nicht angelaufen!)"); o_line();

    xSemaphoreTake(g_flash_mutex, portMAX_DELAY);
    const uint32_t used = bb_used_bytes(&g_blackbox);
    const bool full = g_blackbox.full, ok = g_blackbox.ok;
    const uint32_t written = g_blackbox.records_written, dropped = g_blackbox.records_dropped;
    xSemaphoreGive(g_flash_mutex);
    const uint32_t cap = flash_capacity();

    o_str("flash jedec="); o_hex(flash_jedec_id(), 6);
    o_str(" ok="); o_u32(ok);
    o_str(" capacity="); o_u32(cap);
    o_str(" used="); o_u32(used);
    o_str(" percent="); o_u32(cap ? (uint32_t)((uint64_t)used * 100u / cap) : 0u);
    o_str(" full="); o_u32(full);
    o_line();
    o_str("log records="); o_u32(written); o_str(" dropped="); o_u32(dropped);
    o_str(" queue_drops="); o_u32(g_log_queue_drops); o_line();
    o_str("state armed="); o_u32(g_flight.armed); o_str(" failsafe="); o_u32(g_flight.failsafe);
    o_str(" calibrated="); o_u32(g_flight.calibrated); o_str(" gyro_ok="); o_u32(g_gyro_ok);
    o_str(" mode="); o_str(g_flight.mode == MODE_ANGLE ? "ANGLE" : "RATE");
    o_str(" loop_overruns="); o_u32(g_loop_overruns); o_line();
    o_str("rx uart="); o_u32(g_rx_uart);
    o_str(g_rx_uart ? "" : " (suche...)");
    o_str(" frames="); o_u32(g_rc_frames); o_str(" crc_errors="); o_u32(g_rc_crc_errors);
    o_str(" lq="); o_u32(g_link_quality); o_line();
    o_str("loop avg_us="); o_fix((float)g_loop_us_avg_x10 / 10.0f, 1);
    o_str(" max_us="); o_u32(g_loop_us_max);
    o_str(" period_us min="); o_u32(g_cycle_us_min); o_str(" max="); o_u32(g_cycle_us_max); o_line();
    o_str("config "); o_str(g_cfg_from_flash ? "gespeichert (Flash)" : "Standardwerte");
    o_str(g_cfg_new_pending ? " (Aenderung wartet auf disarm)" : ""); o_line();
    o_str("airmode="); o_u32(g_flight.airmode_active);
    o_str(" runaway_triggered="); o_u32(g_flight.runaway_triggered); o_line();
    o_str("vbat "); o_fix(g_vbat_volts, 2); o_str(" cells="); o_u32(g_battery_cells); o_line();
    o_str("arm_block 0x"); o_hex(g_flight.arm_block, 4); o_line();
}

static void cmd_nav(void)
{
    if (!g_nav_status.gps_configured && !g_nav_status.i2c_configured) {
        say("nav aus (set gps_uart 4, set nav_i2c 2, save, reboot)");
        return;
    }
    static nav_t n;                            /* nicht auf den Stack */
    nav_snapshot(&n);
    const uint32_t now = xTaskGetTickCount();
    o_str("gps "); o_str(!g_nav_status.gps_configured ? "aus" : g_nav_status.gps_talking ? "verbunden" : "keine Antwort");
    o_str(" frames="); o_u32(g_nav_status.gps_frames);
    o_str(" crc_errors="); o_u32(g_nav_status.gps_crc_errors);
    o_str(" fix="); o_u32(n.gps.fix_type); o_str(" ok="); o_u32(n.gps_ok);
    o_str(" sats="); o_u32(n.gps.sats); o_str(" hacc_m="); o_fix(n.gps.h_acc_m, 1); o_line();
    o_str("pos lat_e7="); o_i32(n.gps.lat_e7); o_str(" lon_e7="); o_i32(n.gps.lon_e7);
    o_str(" alt_m="); o_fix(n.gps.alt_msl_m, 1); o_str(" speed_mps="); o_fix(n.gps.speed_mps, 2);
    o_str(" age_ms="); o_u32(n.gps_ms ? now - n.gps_ms : 0u); o_line();
    o_str("mag "); o_str(!g_nav_status.i2c_configured ? "aus" : g_nav_status.mag_found ? mag_name() : "nicht gefunden");
    if (g_nav_status.i2c_configured) o_str(g_nav_status.mag_bus == 2u ? " (T3/R3)" : " (SCL/SDA)");
    o_str(" ok="); o_u32(n.mag_ok); o_str(" heading="); o_fix(n.heading_deg, 1);
    o_str(" x="); o_fix(n.mag_body[0], 3); o_str(" y="); o_fix(n.mag_body[1], 3);
    o_str(" z="); o_fix(n.mag_body[2], 3);
    o_str(" feld="); o_fix(sqrtf(n.mag_body[0] * n.mag_body[0] + n.mag_body[1] * n.mag_body[1] +
                                 n.mag_body[2] * n.mag_body[2]), 3); o_line();
    o_str("baro "); o_str(!g_nav_status.i2c_configured ? "aus" : g_nav_status.baro_addr ? baro_name() : "nicht gefunden");
    if (g_nav_status.baro_addr) { o_str(" 0x"); o_hex(g_nav_status.baro_addr, 2); }
    o_str(" ok="); o_u32(n.baro_ok); o_str(" pa="); o_fix(n.pressure_pa, 1);
    o_str(" temp="); o_fix(n.baro_temp_c, 1); o_str(" alt_m="); o_fix(n.baro_alt_m, 2); o_line();
    o_str("hoehe ok="); o_u32(g_flight.alt_est.valid); o_str(" h_m="); o_fix(g_flight.alt_est.h, 2);
    o_str(" v_mps="); o_fix(g_flight.alt_est.v, 2); o_str(" acc_fehler="); o_fix(g_flight.alt_est.b, 2); o_line();
    o_str("home ok="); o_u32(n.home_ok); o_str(" dist_m="); o_fix(n.home_dist_m, 1);
    o_str(" bearing="); o_fix(n.home_bearing_deg, 0); o_line();
}

static void cmd_magcal(void)
{
    if (refuse_if_armed()) return;
    if (!g_nav_status.mag_found) { say("ERR Kompass nicht gefunden (nav_i2c, Kabel, i2cscan)"); return; }
    cfg_edit_init();
    say("Kompass: Drohne 30 s langsam in alle Richtungen drehen, auch auf den Kopf und auf jede Seite ...");
    float lo[3] = { 99, 99, 99 }, hi[3] = { -99, -99, -99 };
    uint32_t last = g_nav_status.mag_count, samples = 0;
    for (int i = 0; i < 1500; i++) {
        vTaskDelay(pdMS_TO_TICKS(20));
        if (!tud_cdc_connected() || g_flight.armed) return;
        if (g_nav_status.mag_count == last) continue;
        last = g_nav_status.mag_count;
        samples++;
        taskENTER_CRITICAL();
        const float r[3] = { g_nav_status.mag_raw[0], g_nav_status.mag_raw[1], g_nav_status.mag_raw[2] };
        taskEXIT_CRITICAL();
        for (int k = 0; k < 3; k++) {
            if (r[k] < lo[k]) lo[k] = r[k];
            if (r[k] > hi[k]) hi[k] = r[k];
        }
    }
    /* Erdfeld ca. 0.48 G: jede Achse muss etwa von -0.48 bis +0.48 gelaufen sein */
    o_str("Bereich x="); o_fix(hi[0] - lo[0], 3); o_str(" y="); o_fix(hi[1] - lo[1], 3);
    o_str(" z="); o_fix(hi[2] - lo[2], 3); o_str(" G, Werte="); o_u32(samples); o_line();
    for (int k = 0; k < 3; k++) {
        if (samples < 500 || hi[k] - lo[k] < 0.7f || hi[k] - lo[k] > 1.4f) {
            say("ERR nicht alle Richtungen erfasst oder Stoerung in der Naehe, nochmals (nichts geaendert)");
            return;
        }
    }
    for (int k = 0; k < 3; k++) cfg_edit.nav.mag_offset[k] = 0.5f * (hi[k] + lo[k]);
    push_config();
    o_str("mag_offset x="); o_fix(cfg_edit.nav.mag_offset[0], 4);
    o_str(" y="); o_fix(cfg_edit.nav.mag_offset[1], 4);
    o_str(" z="); o_fix(cfg_edit.nav.mag_offset[2], 4); o_line();
    say("OK (dauerhaft erst mit save)");
}

static void cmd_magalign(void)
{
    if (refuse_if_armed()) return;
    if (!g_nav_status.mag_found) { say("ERR Kompass nicht gefunden (nav_i2c, Kabel, i2cscan)"); return; }
    if (fabsf(g_flight.attitude_deg[0]) > 10.0f || fabsf(g_flight.attitude_deg[1]) > 10.0f) {
        say("ERR Drohne waagrecht hinstellen, Nase nach Norden");
        return;
    }
    cfg_edit_init();
    float sum[3] = { 0, 0, 0 }, err;
    uint32_t last = g_nav_status.mag_count;
    int samples = 0;
    for (int i = 0; i < 150 && samples < 25; i++) {
        vTaskDelay(pdMS_TO_TICKS(20));
        if (g_nav_status.mag_count == last) continue;
        last = g_nav_status.mag_count;
        samples++;
        taskENTER_CRITICAL();
        for (int k = 0; k < 3; k++) sum[k] += g_nav_status.mag_raw[k];
        taskEXIT_CRITICAL();
    }
    if (samples < 25) { say("ERR Kompass liefert keine Werte"); return; }
    for (int k = 0; k < 3; k++) sum[k] /= (float)samples;
    const int al = nav_find_align(sum, cfg_edit.nav.mag_offset, &err);
    if (al < 0) {
        say("ERR nicht eindeutig: zuerst magcal, weg von Metall, Nase genau nach Norden (nichts geaendert)");
        return;
    }
    cfg_edit.nav.mag_align = (float)al;
    push_config();
    o_str("mag_align="); o_u32((uint32_t)al); o_str(" Abweichung="); o_fix(err, 1); o_line();
    say("OK (dauerhaft erst mit save)");
}

static void cmd_i2cscan(void)
{
    if (refuse_if_armed()) return;
    if (!g_nav_status.i2c_configured) { say("ERR zuerst: set nav_i2c 2, save, reboot"); return; }
    nav_scan_result_t r;
    if (!nav_request_scan(&r)) { say("ERR keine Antwort vom Navigations-Task"); return; }
    for (unsigned b = 0; b < g_nav_status.mag_bus; b++) {
        o_str(b ? "T3/R3:   " : "SCL/SDA: "); o_u32(r.count[b]);
        for (unsigned k = 0; k < r.count[b] && k < sizeof(r.addr[b]); k++) { o_str(" 0x"); o_hex(r.addr[b][k], 2); }
        o_line();
    }
    say("(Kompass: 0x0D, 0x2C oder 0x0C bis 0x0F. Barometer: 0x76 oder 0x77)");
}

static void cmd_status(void)
{
    const flight_t *f = &g_flight;
    o_str("att r="); o_fix(f->attitude_deg[0], 1);
    o_str(" p="); o_fix(f->attitude_deg[1], 1);
    o_str(" y="); o_fix(f->attitude_deg[2], 1);
    o_str(" gyro r="); o_fix(f->gyro_f[0], 1);
    o_str(" p="); o_fix(f->gyro_f[1], 1);
    o_str(" y="); o_fix(f->gyro_f[2], 1);
    o_str(" rc");
    for (int i = 0; i < 6; i++) { o_str(" "); o_u32(g_rc_channels[i]); }
    o_str(" sp r="); o_i32((int32_t)f->setpoint[0]);
    o_str(" p="); o_i32((int32_t)f->setpoint[1]);
    o_str(" y="); o_i32((int32_t)f->setpoint[2]);
    o_str(" armed="); o_u32(f->armed);
    o_str(" fs="); o_u32(f->failsafe);
    o_str(" vbat="); o_fix(g_vbat_volts, 2);
    o_line();
}

static void cmd_live(void)
{
    stream_period_ms = 0;
    say("LIVE (beliebige Taste beendet)");
    while (tud_cdc_connected()) {
        if (tud_cdc_available()) {
            uint8_t c;
            while (tud_cdc_available()) tud_cdc_read(&c, 1);
            break;
        }
        cmd_status();
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    say("OK");
}

static bool refuse_if_armed(void)
{
    if (g_flight.armed) {
        say("ERR armed");
        return true;
    }
    return false;
}

static void cmd_dump(void)
{
    if (refuse_if_armed()) return;
    g_cli_busy = true;
    xSemaphoreTake(g_flash_mutex, portMAX_DELAY);
    bb_flush(&g_blackbox);
    const uint32_t total = bb_used_bytes(&g_blackbox);

    o_str("DUMP "); o_u32(total); o_line();
    static uint8_t buf[1024];
    bool ok = true;
    for (uint32_t addr = 0; addr < total && ok; addr += sizeof(buf)) {
        const uint32_t n = (total - addr < sizeof(buf)) ? total - addr : sizeof(buf);
        ok = flash_read(addr, buf, n) && write_raw(buf, n);
    }
    tud_cdc_write_flush();
    xSemaphoreGive(g_flash_mutex);
    g_cli_busy = false;
    o_line();
    say(ok ? "OK" : "ERR read");
}

static uint32_t last_percent;
static void erase_progress(uint32_t percent)
{
    if (percent / 10 != last_percent / 10 || percent == 100) {
        o_str("ERASE "); o_u32(percent); o_str("%"); o_line();
    }
    last_percent = percent;
}

static void cmd_erase(bool all)
{
    if (refuse_if_armed()) return;
    g_cli_busy = true;
    xSemaphoreTake(g_flash_mutex, portMAX_DELAY);
    bool ok;
    if (all) {
        say("ERASE ALL (dauert bis 200 s)");
        ok = bb_erase_all(&g_blackbox);
    } else {
        last_percent = 0;
        ok = bb_erase_used(&g_blackbox, erase_progress);
    }
    g_blackbox.records_written = 0;
    g_blackbox.records_dropped = 0;
    xSemaphoreGive(g_flash_mutex);
    g_cli_busy = false;
    say(ok ? "OK" : "ERR erase");
}

static void cmd_reboot(bool dfu)
{
    if (refuse_if_armed()) return;
    if (dfu && watchdog_running()) {
        /* der Watchdog wuerde den Bootloader nach 100 ms zuruecksetzen */
        say("ERR dfu: seit dem Einschalten schon gearmt - USB und Akku kurz trennen, dann nochmals");
        return;
    }
    say(dfu ? "OK dfu" : "OK reboot");
    vTaskDelay(pdMS_TO_TICKS(100));
    system_reboot(dfu);
}

static void handle_line(char *line)
{
    while (*line == ' ') line++;
    if (!*line) return;
    if (!strcmp(line, "help") || !strcmp(line, "?")) cmd_help();
    else if (!strcmp(line, "info")) cmd_info();
    else if (!strcmp(line, "status")) cmd_status();
    else if (!strcmp(line, "live")) cmd_live();
    else if (!strcmp(line, "dump")) cmd_dump();
    else if (!strcmp(line, "erase")) cmd_erase(false);
    else if (!strcmp(line, "erase all")) cmd_erase(true);
    else if (!strcmp(line, "dfu")) cmd_reboot(true);
    else if (!strcmp(line, "reboot")) cmd_reboot(false);
    else if (!strcmp(line, "get")) cmd_get("");
    else if (!strncmp(line, "get ", 4)) cmd_get(line + 4);
    else if (!strncmp(line, "set ", 4)) cmd_set(line + 4);
    else if (!strcmp(line, "save")) cmd_save();
    else if (!strcmp(line, "diff")) cmd_diff();
    else if (!strcmp(line, "defaults")) cmd_defaults();
    else if (!strncmp(line, "motor ", 6)) cmd_motor(line + 6);
    else if (!strncmp(line, "motors ", 7)) cmd_motors(line + 7);
    else if (!strncmp(line, "motor_dir ", 10)) cmd_motor_dir(line + 10);
    else if (!strcmp(line, "acccal")) cmd_acccal();
    else if (!strcmp(line, "gyrocal")) cmd_gyrocal();
    else if (!strcmp(line, "nav")) cmd_nav();
    else if (!strcmp(line, "magcal")) cmd_magcal();
    else if (!strcmp(line, "magalign")) cmd_magalign();
    else if (!strcmp(line, "i2cscan")) cmd_i2cscan();
    else if (!strcmp(line, "version")) cmd_version();
    else if (!strcmp(line, "params")) cmd_params();
    else if (!strncmp(line, "stream ", 7)) cmd_stream(line + 7);
    else if (!strcmp(line, "echo")) say("");
    else if (!strncmp(line, "echo ", 5)) say(line + 5);
    else { o_str("ERR unbekannt: "); o_str(line); o_line(); }
}

static void flash_wait_hook(void)
{
    vTaskDelay(1);
}

static void cli_task(void *arg)
{
    (void)arg;
    flash_set_wait_hook(flash_wait_hook);
    char line[96];
    uint32_t len = 0;
    bool was_connected = false;
    for (;;) {
        const bool connected = tud_cdc_connected();
        if (!connected) {
            if (was_connected) {
                /* Configurator/Terminal geschlossen oder Kabel ab: Motortest sofort aus */
                motor_test_stop();
                stream_period_ms = 0;
                len = 0;
            }
            was_connected = false;
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        was_connected = true;
        if (stream_period_ms && (int32_t)(xTaskGetTickCount() - stream_next) >= 0) {
            stream_next += pdMS_TO_TICKS(stream_period_ms);
            if ((int32_t)(xTaskGetTickCount() - stream_next) > 0) stream_next = xTaskGetTickCount();
            send_tlm();
        }
        if (!tud_cdc_available()) {
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }
        uint8_t c;
        while (tud_cdc_read(&c, 1) == 1) {
            if (c == '\r' || c == '\n') {
                line[len] = 0;
                handle_line(line);
                len = 0;
            } else if (len < sizeof(line) - 1) {
                line[len++] = (char)c;
            }
        }
    }
}

void usb_cli_start(void)
{
    xTaskCreate(usb_device_task, "usbd", 1024, NULL, 2, NULL);
    xTaskCreate(cli_task, "cli", 1024, NULL, 1, NULL);
}
