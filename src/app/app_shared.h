/*
 * app_shared.h - Zustand, den mehrere Tasks lesen (Regelung, Logging, USB, Status)
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "FreeRTOS.h"
#include "semphr.h"
#include "blackbox.h"
#include "flight.h"
#include "logrec.h"
#include "nav.h"
#include "queue.h"

#include "fw_version.h"   /* FW_GIT_HASH, beim Build erzeugt */

/* Flugsteuerung: wird nur vom Regel-Task geschrieben, andere Tasks lesen
 * fuer Anzeigezwecke (kleine Inkonsistenzen sind dort unkritisch). */
extern flight_t           g_flight;
extern volatile uint16_t  g_rc_channels[CRSF_NUM_CHANNELS];
extern volatile uint8_t   g_link_quality;
extern volatile uint32_t  g_rc_frames, g_rc_crc_errors;
extern volatile float     g_vbat_volts;
extern volatile bool      g_gyro_ok;
extern volatile uint32_t  g_loop_overruns;
extern volatile uint32_t  g_log_queue_drops;

/* Blackbox: Zugriff nur mit g_flash_mutex */
extern blackbox_t         g_blackbox;
extern SemaphoreHandle_t  g_flash_mutex;

/* true, solange ueber USB geloescht oder heruntergeladen wird -> nicht armen */
extern volatile bool      g_cli_busy;

/* Neue Einstellungen fuer den Regel-Task (wird nur disarmed uebernommen) */
extern flight_config_t    g_cfg_new;
extern volatile bool      g_cfg_new_pending;
extern volatile bool      g_cfg_from_flash;        /* beim Start gespeicherte Werte geladen */

/* Motortest (nur disarmed, ohne Propeller) */
extern volatile float     g_motor_test_value[4];
extern volatile uint32_t  g_motor_test_until_ms;
extern volatile bool      g_acc_cal_request;
extern volatile bool      g_gyro_cal_request;

/* Drehrichtung im ESC umstellen: Anfrage (Ausgang 0..3) << 4 | Richtung 1..2 */
typedef enum { MOTOR_DIR_IDLE = 0, MOTOR_DIR_DONE, MOTOR_DIR_ABORTED } motor_dir_state_t;
extern volatile uint8_t   g_motor_dir_request;
extern volatile motor_dir_state_t g_motor_dir_state;

/* Empfaenger: gefundener UART (0 = noch keiner), Ausgaenge nach motorN_out */
extern volatile uint8_t   g_rx_uart;
extern volatile uint16_t  g_motor_out[4];
extern volatile uint8_t   g_battery_cells;

/* Zeitmessung der Regelschleife [us] */
extern volatile uint32_t  g_loop_us_max, g_loop_us_avg_x10;
extern volatile uint32_t  g_cycle_us_min, g_cycle_us_max;

/* Navigation (nav_task.c): nur messen, aufzeichnen, anzeigen */
typedef struct {
    bool     gps_configured, i2c_configured;
    bool     gps_talking;                    /* gueltige UBX-Pakete */
    uint32_t gps_baud, gps_frames, gps_crc_errors;
    uint8_t  mag_bus;                        /* 1 = SCL/SDA, 2 = T3/R3 */
    bool     mag_found;
    uint8_t  baro_addr;                      /* 0 = nicht gefunden */
    float    mag_raw[3];                     /* Gauss, Sensorachsen, ohne Korrektur */
    uint32_t mag_count;
} nav_status_t;
extern nav_t              g_nav;             /* schreibt nur der Navigations-Task */
extern nav_status_t       g_nav_status;
extern QueueHandle_t      g_nav_log_queue;   /* fertige Datensaetze (LOGREC_SIZE), NULL = aus */
void     nav_task_start(const flight_config_t *cfg);
typedef struct { uint8_t count[2], addr[2][8]; } nav_scan_result_t;   /* [0] SCL/SDA, [1] T3/R3 */
bool     nav_request_scan(nav_scan_result_t *out);   /* I2C-Adressen suchen, wartet auf den Task */
void     nav_snapshot(nav_t *out);           /* zusammenhaengende Kopie */

void     usb_cli_start(void);
uint32_t config_store_addr(void);
int      config_store_load(flight_config_t *cfg);
bool     config_store_save(const flight_config_t *cfg);
