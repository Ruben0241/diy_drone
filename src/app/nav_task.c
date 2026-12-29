/*
 * nav_task.c - GPS, Kompass und Barometer einlesen (Return Home, Stufe 1)
 *
 * Laeuft nur, wenn gps_uart oder nav_i2c eingeschaltet ist. Der Regel-Task liest nur die
 * Barometerhoehe (Hoehe halten, Safe Landing) und prueft selbst, ob neue Werte kommen.
 * Faellt ein Sensor aus, fliegt die Drohne normal weiter.
 */
#include <string.h>

#include "app_shared.h"
#include "i2c.h"
#include "navsensors.h"
#include "rx_uart.h"
#include "system.h"
#include "task.h"
#include "ubx.h"

#define TICK_MS        5u
#define GPS_LISTEN_MS  1500u     /* so lange auf NAV-PVT warten, dann naechste Baudrate */
#define SENSOR_RETRY_MS 2000u    /* fehlende Sensoren neu suchen (nur disarmed) */
#define SENSOR_STALE_MS 1000u
#define LOG_MS         100u

nav_t         g_nav;
nav_status_t  g_nav_status;
QueueHandle_t g_nav_log_queue;

void nav_snapshot(nav_t *out)
{
    taskENTER_CRITICAL();
    *out = g_nav;
    taskEXIT_CRITICAL();
}

static volatile bool     scan_request;
static nav_scan_result_t scan_result;

bool nav_request_scan(nav_scan_result_t *out)
{
    scan_request = true;
    for (int i = 0; i < 100 && scan_request; i++) vTaskDelay(pdMS_TO_TICKS(10));
    if (scan_request) return false;
    *out = scan_result;
    return true;
}

static void do_scan(void)
{
    memset(&scan_result, 0, sizeof(scan_result));
    for (unsigned bus = 0; bus < g_nav_status.mag_bus; bus++) {
        for (uint8_t a = 0x08; a < 0x78; a++) {
            if (!i2c_probe((i2c_bus_t)bus, a)) continue;
            uint8_t *n = &scan_result.count[bus];
            if (*n < sizeof(scan_result.addr[bus])) scan_result.addr[bus][*n] = a;
            (*n)++;
        }
    }
    __DMB();
    scan_request = false;
}

static void wait_ms(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }

/* Modul mit der vermuteten Baudrate ansprechen und auf 115200 / 10 Hz / NAV-PVT stellen */
static void gps_configure(uint32_t baud)
{
    uint8_t pkt[UBX_CONFIG_MAX];
    const uint32_t n = ubx_build_config(pkt);
    gps_uart_open(baud);
    wait_ms(20);
    gps_uart_write(pkt, n);
    wait_ms(50);
    if (baud != 115200u) gps_uart_open(115200u);
    g_nav_status.gps_baud = baud;
}

static void nav_task(void *arg)
{
    (void)arg;
    static const uint32_t bauds[] = { 115200u, 38400u, 9600u };
    static ubx_parser_t parser;
    nav_t n;                                   /* Arbeitskopie, am Ende jedes Durchgangs veroeffentlicht */
    nav_init(&n);
    ubx_parser_init(&parser);
    unsigned baud_i = 0;
    uint32_t t_gps_try = 0, t_sensor_try = 0, t_mag = 0, t_baro = 0, t_log = 0;
    bool baro_found = false;

    const i2c_bus_t mag_bus = g_nav_status.mag_bus == 2u ? I2C_BUS_2 : I2C_BUS_1;
    if (g_nav_status.i2c_configured) {
        i2c_init(I2C_BUS_1);
        if (mag_bus != I2C_BUS_1) i2c_init(mag_bus);
    }
    if (g_nav_status.gps_configured) gps_configure(bauds[0]);
    t_gps_try = xTaskGetTickCount();
    t_sensor_try = t_gps_try - SENSOR_RETRY_MS;

    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        uint32_t now = xTaskGetTickCount();
        const bool armed = g_flight.armed;

        if (g_nav_status.gps_configured) {
            uint8_t b;
            gps_fix_t fix;
            while (gps_uart_read(&b)) {
                if (ubx_parser_feed(&parser, b, &fix)) {
                    nav_on_gps(&n, &fix, now);
                    t_gps_try = now;
                    g_nav_status.gps_talking = true;
                }
            }
            g_nav_status.gps_frames = parser.frames_ok;
            g_nav_status.gps_crc_errors = parser.crc_errors;
            if (now - t_gps_try > GPS_LISTEN_MS) {
                /* nichts gehoert (auch nach einem Neustart des Moduls im Flug): neu einstellen */
                g_nav_status.gps_talking = false;
                baud_i = (baud_i + 1u) % (sizeof(bauds) / sizeof(bauds[0]));
                gps_configure(bauds[baud_i]);
                t_gps_try = now = xTaskGetTickCount();
            }
        }

        if (g_nav_status.i2c_configured) {
            if (scan_request && !armed) do_scan();
            if ((!g_nav_status.mag_found || !baro_found) && !armed && now - t_sensor_try >= SENSOR_RETRY_MS) {
                /* nur den Bus neu starten, an dem etwas fehlt */
                if (!baro_found || mag_bus == I2C_BUS_1) i2c_init(I2C_BUS_1);
                if (!g_nav_status.mag_found) {
                    if (mag_bus != I2C_BUS_1) i2c_init(mag_bus);
                    g_nav_status.mag_found = mag_init(mag_bus, wait_ms);
                }
                if (!baro_found) baro_found = baro_init(wait_ms);
                g_nav_status.baro_addr = baro_address();
                now = t_sensor_try = t_mag = t_baro = xTaskGetTickCount();
            }
            float g[3], p, t;
            if (g_nav_status.mag_found) {
                if (mag_read(g)) {
                    t_mag = now;
                    memcpy(g_nav_status.mag_raw, g, sizeof(g));
                    g_nav_status.mag_count++;
                    nav_on_mag(&n, &g_flight.cfg.nav, g, g_flight.attitude_deg[0], g_flight.attitude_deg[1], now);
                } else if (now - t_mag > SENSOR_STALE_MS) {
                    g_nav_status.mag_found = false;
                }
            }
            if (baro_found) {
                if (baro_read(&p, &t)) {
                    t_baro = now;
                    nav_on_baro(&n, p, t, armed, now);
                } else if (now - t_baro > SENSOR_STALE_MS) {
                    baro_found = false;
                    g_nav_status.baro_addr = 0;
                }
            }
        }

        nav_update(&n, armed, now);
        taskENTER_CRITICAL();
        g_nav = n;
        taskEXIT_CRITICAL();

        if (armed && now - t_log >= LOG_MS) {
            t_log = now;
            uint8_t rec[LOGREC_SIZE];
            logrec_encode_nav(&n, micros(), rec);
            (void)xQueueSend(g_nav_log_queue, rec, 0);
        }
        if ((int32_t)(xTaskGetTickCount() - wake) > 50) wake = xTaskGetTickCount();   /* nach langem Warten */
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(TICK_MS));
    }
}

void nav_task_start(const flight_config_t *cfg)
{
    nav_init(&g_nav);
    g_nav_status.gps_configured = cfg->gps_uart >= 1.0f;
    g_nav_status.i2c_configured = cfg->nav_i2c >= 0.5f;
    g_nav_status.mag_bus = cfg->nav_i2c >= 1.5f ? 2u : 1u;
    if (!g_nav_status.gps_configured && !g_nav_status.i2c_configured) return;
    g_nav_log_queue = xQueueCreate(4, LOGREC_SIZE);
    configASSERT(g_nav_log_queue != NULL);
    xTaskCreate(nav_task, "nav", 768, NULL, 2, NULL);
}
