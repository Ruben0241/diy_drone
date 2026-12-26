/*
 * alt.h - Hoehe halten und Safe Landing (nur Hoehe, kein Ort: die Drohne kann mit dem Wind driften)
 *
 * Schaetzer:  Beschleunigung nach oben (1 kHz) wird zu Geschwindigkeit und Hoehe integriert,
 *             das Barometer (16-40 Hz) korrigiert Hoehe, Geschwindigkeit und Nullpunktfehler:
 *               h' = v + 3w e,  v' = a - b + 3w^2 e,  b' = -w^3 e,   e = h_Baro - h
 *             (alle drei Pole bei -w)
 *             Propellerwind am Boden: das Barometer misst bis zu 12 m zu tief (Logs vom 26.12.2026).
 *             Deshalb zaehlt es vor dem Abheben gar nicht, und unplausible Spruenge werden uebergangen;
 *             so lange fuehrt nur der Beschleunigungssensor.
 * Regler:     Hoehenfehler -> Soll-Steiggeschwindigkeit (P) -> Gas (PI um das Schwebegas),
 *             Gas / cos(Neigung)^0.5, weil der Schub quadratisch mit dem Gas waechst.
 *
 * Kein Hardwarebezug: laeuft gleich auf dem PC und in der Simulation.
 */
#pragma once

#include <stdbool.h>

typedef struct {
    float hold_ch, hold_min_us, hold_max_us;   /* Schalter Hoehe halten, Kanal 0 = aus */
    float land_ch, land_min_us, land_max_us;   /* Schalter Safe Landing, Kanal 0 = aus */
    float kp_h;             /* 1/s: Soll-Geschwindigkeit pro Meter Fehler */
    float kp_v, ki_v;       /* Gas (0..1) pro m/s bzw. pro m */
    float climb_max;        /* m/s, Hoehe halten mit Gasstick */
    float land_speed;       /* m/s, unterhalb von 5 m ueber dem Startpunkt */
    float land_speed_high;  /* m/s, oberhalb von 8 m */
    float land_failsafe;    /* 1 = laufende Landung bei Funkverlust fertig machen, 0 = Motoren sofort aus */
    float land_tilt_deg;    /* Ausweichen mit den Sticks waehrend der Landung, 0 = Sticks wirkungslos */
} alt_config_t;

/* ---------- Schaetzer ---------- */

#define ALT_BARO_TIMEOUT_S  0.3f

typedef struct {
    float h, v, b;          /* m, m/s, m/s^2 (Nullpunktfehler der Beschleunigung) */
    float age_s;            /* seit dem letzten Barometerwert */
    float good_s;           /* so lange laeuft der Schaetzer schon ohne Unterbruch */
    bool  init;
    bool  valid;            /* brauchbar fuer die Regelung */
    /* unplausibles Barometer uebergehen */
    bool  gated;            /* Barometer misst ploetzlich viel zu tief und wird nicht verwendet */
    float deep_s;           /* so lange ohne Unterbruch schon mehr als NEAR_GROUND_M zu tief */
    float gate_s, clean_s;  /* seit wann uebergangen bzw. wieder plausibel */
    float gate_max_s;       /* so lange hoechstens uebergehen, von flight.c gesetzt; 0 = nie uebergehen */
    float trust_s;          /* danach: so lange gilt das Barometer wieder ohne Pruefung */
    float z_lpf;            /* fuer die Steiggeschwindigkeit nur aus dem Barometer */
    float undo_h, undo_v, undo_b;   /* Korrekturen der letzten 0.5 s: am Anfang eines Sprungs waren sie falsch */
    float jump;             /* Hoehe neu auf das Barometer gesetzt: Sprung, vom Regler abzuholen */
    /* vor dem Abheben */
    bool  on_ground;
    float thr;              /* aktuelles Gas, von flight.c gesetzt */
    float lift_v;           /* m/s, nur aus der Beschleunigung */
    float ok_s, thr_s, last_z;
} alt_est_t;

void alt_est_init(alt_est_t *e);
/* jeden Zyklus: acc_up = Beschleunigung nach oben ohne Erdanziehung [m/s^2] */
void alt_est_predict(alt_est_t *e, float acc_up, float dt);
/* beim Armen: steht am Boden (Hoehe 0), bis das Abheben erkannt wird */
void alt_est_ground(alt_est_t *e);
/* bei jedem neuen Barometerwert */
void alt_est_correct(alt_est_t *e, float baro_alt_m);

/* ---------- Regler ---------- */

typedef enum {
    ALT_OFF = 0,
    ALT_HOLD,
    ALT_LAND,
    ALT_LAND_LEVEL,         /* Landung verlangt, aber kein Barometer: nur waagrecht, Gas vom Piloten */
    ALT_LAND_BLIND,         /* Barometer waehrend der Landung ausgefallen: Gas knapp unter Schweben */
    ALT_RESUME,             /* Landung abgebrochen: Hoehe halten, bis der Gasstick zum Schwebegas passt */
} alt_mode_t;

typedef struct {
    alt_mode_t mode;
    float hover;            /* gelerntes Schwebegas */
    float learned_s;
    float hover_ref;        /* Bezug fuer die Bodenerkennung, waehrend der Landung nachgefuehrt */
    float thr_lpf;          /* zuletzt verwendetes Gas, geglaettet */
    float i_thr;            /* Integrator: enthaelt das Schwebegas */
    float target_h, target_v;
    float stick_ref;        /* Gasstick beim Einschalten */
    float land_s;           /* Zeit mit erkanntem Bodenkontakt */
    float land_v, land_a;   /* geglaettet (0.3 s) fuer die Bodenerkennung */
    bool  near_ground;      /* Landung: Barometer spuert den Boden -> Gas nie mehr ueber das Schwebegas */
    float near_s;
    float clear_s;
    float cap;              /* Obergrenze fuer das Gas in Bodennaehe */
    float blend;            /* 1 -> 0 nach dem Ausschalten: weicher Uebergang zum Stick */
    float out;              /* letztes Gas */
} alt_ctrl_t;

static inline bool alt_is_landing(alt_mode_t m) { return m == ALT_LAND || m == ALT_LAND_LEVEL || m == ALT_LAND_BLIND; }

void  alt_ctrl_init(alt_ctrl_t *c);
void  alt_ctrl_start(alt_ctrl_t *c, alt_mode_t mode, const alt_est_t *e, float stick);
void  alt_ctrl_stop(alt_ctrl_t *c);
/* ALT_RESUME: true, sobald der Pilot das Gas ohne Sprung uebernehmen kann */
bool  alt_ctrl_pickup(const alt_ctrl_t *c, const alt_est_t *e, float stick);
/* Rueckgabe: Gas 0..1. cos_tilt: 1 = waagrecht. */
float alt_ctrl_step(alt_ctrl_t *c, const alt_config_t *cfg, const alt_est_t *e,
                    float stick, float cos_tilt, float dt);
/* waehrend der Landung jeden Zyklus: true, wenn die Drohne sicher am Boden steht */
bool  alt_ctrl_landed(alt_ctrl_t *c, const alt_est_t *e, float acc_up, float dt);
/* Schwebegas im normalen Flug lernen */
void  alt_ctrl_learn(alt_ctrl_t *c, const alt_est_t *e, float throttle, float acc_up, float cos_tilt, float dt);
