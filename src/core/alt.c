#include "alt.h"
#include "util.h"
#include <math.h>
#include <string.h>

#define EST_W          1.0f     /* rad/s: darunter fuehrt das Barometer, darueber der Beschleunigungssensor */
#define GATE_LOW       0.8f     /* m: ploetzlich so viel zu tief -> Propellerwind am Boden */
#define GATE_CLEAN_S   0.3f     /* so lange wieder plausibel -> wieder verwenden */
#define GATE_TRUST_S   4.0f     /* nach zu langem Uebergehen: dem Barometer wieder ganz glauben */
#define NEAR_GROUND_M  1.5f     /* m: so grosse Spruenge gibt es nur in Bodennaehe (Logs: 2 bis 12 m) */
#define EST_ERR_MAX    2.0f     /* m */
#define EST_SLOPE_S    0.5f
#define EST_BIAS_MAX   1.5f     /* m/s^2 */
#define EST_READY_S    2.0f

#define THR_MIN        0.10f
#define THR_MAX        0.75f
#define HOVER_MIN      0.15f    /* Schwebegas noch unbekannt: zuletzt geflogenes Gas in diesem Bereich */
#define HOVER_MAX      0.60f
#define STICK_DEADBAND 0.08f
#define LAND_ACC_TOL   1.5f     /* m/s^2 */
#define LAND_TIME_S    1.0f
#define LAND_TIME_NEAR_S 0.6f   /* Bodennaehe schon erkannt */
#define BLEND_S        0.5f

void alt_est_init(alt_est_t *e) { memset(e, 0, sizeof(*e)); }

void alt_est_predict(alt_est_t *e, float acc_up, float dt)
{
    e->age_s += dt;
    if (!e->init) return;
    if (e->age_s > ALT_BARO_TIMEOUT_S || !isfinite(acc_up)) {
        alt_est_init(e);                       /* neu beginnen, sobald wieder Werte kommen */
        return;
    }
    const float a = acc_up - e->b;
    e->good_s += dt;
    e->valid = e->good_s >= EST_READY_S;
    if (e->on_ground) {
        e->h = e->v = 0.0f;
        if (e->thr < 0.05f) e->b = constrainf(e->b + a * dt / 2.0f, -EST_BIAS_MAX, EST_BIAS_MAX);
        e->lift_v = maxf(0.0f, e->lift_v + a * dt - e->lift_v * dt);
        if (e->thr > 0.25f) e->thr_s += dt;
        if (e->lift_v > 0.7f || e->ok_s > 0.5f || e->thr_s > 6.0f) {
            e->on_ground = false;
            e->h = maxf(e->last_z, 0.0f);  /* misst es noch zu tief, wird es gleich uebergangen */
            e->v = minf(e->lift_v, 1.5f);
        }
        return;
    }
    e->h += e->v * dt + 0.5f * a * dt * dt;
    e->v += a * dt;
}

void alt_est_ground(alt_est_t *e)
{
    e->on_ground = true;
    e->h = e->v = e->lift_v = e->ok_s = e->thr_s = e->jump = e->last_z = 0.0f;
    e->gated = false;
}

void alt_est_correct(alt_est_t *e, float z)
{
    if (!isfinite(z)) return;
    if (!e->init) {
        const bool ground = e->on_ground;
        const float thr = e->thr, gate_max = e->gate_max_s;
        alt_est_init(e);
        e->h = ground ? 0.0f : z;
        e->z_lpf = z;
        e->on_ground = ground;
        e->thr = thr;
        e->gate_max_s = gate_max;
        e->init = true;
        return;
    }
    const float dt = minf(e->age_s, 0.1f);     /* Abstand der Barometerwerte */
    e->age_s = 0.0f;
    e->last_z = z;
    e->z_lpf += (z - e->z_lpf) * constrainf(dt / EST_SLOPE_S, 0.0f, 1.0f);
    if (e->on_ground) {
        /* Am Boden drueckt der Propellerwind den Wert weit unter 0. Mit Gas und trotzdem plausibel: in der Luft */
        e->ok_s = (e->thr > 0.15f && z > -GATE_LOW) ? e->ok_s + dt : 0.0f;
        return;
    }
    float err = z - e->h;
    e->trust_s = maxf(0.0f, e->trust_s - dt);
    if (e->trust_s > 0.0f || e->gate_max_s <= 0.0f) {
        e->gated = false;
    } else if (err < -GATE_LOW && (e->gated || z - e->z_lpf < -GATE_LOW)) {
        /* Nur ein Sprung zaehlt: weicht der Wert langsam ab, ist eher die eigene Rechnung falsch */
        if (!e->gated) {
            e->gate_s = e->deep_s = 0.0f;
            e->h -= e->undo_h; e->v -= e->undo_v; e->b -= e->undo_b;
            e->undo_h = e->undo_v = e->undo_b = 0.0f;
        }
        e->gated = true;
        e->deep_s = (err < -NEAR_GROUND_M) ? e->deep_s + dt : 0.0f;
        e->clean_s = 0.0f;
    } else if (e->gated) {
        e->clean_s += dt;
        if (e->clean_s > GATE_CLEAN_S) e->gated = false;
    }
    if (e->gated) {
        e->gate_s += dt;
        if (e->gate_s > e->gate_max_s) {
            /* Kein kurzer Sprung: eher ist die eigene Rechnung falsch. Neu auf das Barometer setzen. */
            e->jump += err;
            e->h = z;
            e->v = constrainf((z - e->z_lpf) / EST_SLOPE_S, -2.0f, 2.0f);
            e->trust_s = GATE_TRUST_S;
            e->gated = false;
        }
        return;
    }
    err = constrainf(err, -EST_ERR_MAX, EST_ERR_MAX);
    const float dh = 3.0f * EST_W * err * dt, dv = 3.0f * EST_W * EST_W * err * dt;
    const float b = constrainf(e->b - EST_W * EST_W * EST_W * err * dt, -EST_BIAS_MAX, EST_BIAS_MAX);
    const float keep = 1.0f - dt / 0.5f;
    e->undo_h = keep * e->undo_h + dh;
    e->undo_v = keep * e->undo_v + dv;
    e->undo_b = keep * e->undo_b + b - e->b;
    e->h += dh;
    e->v += dv;
    e->b = b;
}

void alt_ctrl_init(alt_ctrl_t *c) { memset(c, 0, sizeof(*c)); }

static float hover_guess(const alt_ctrl_t *c)
{
    if (c->learned_s >= 1.0f) return c->hover;
    return constrainf(c->thr_lpf, HOVER_MIN, HOVER_MAX);
}

void alt_ctrl_learn(alt_ctrl_t *c, const alt_est_t *e, float throttle, float acc_up, float cos_tilt, float dt)
{
    c->thr_lpf += (throttle - c->thr_lpf) * constrainf(dt / 0.3f, 0.0f, 1.0f);

    /* Nur lernen, wenn die Drohne sicher fliegt und ihr Gewicht traegt: ueber 1 m, fast ohne
     * Steigen/Sinken. Am Boden waere das Gas viel kleiner als das Schwebegas. */
    bool ok = e->valid && e->h > 1.0f && fabsf(e->v) < 0.5f && fabsf(acc_up - e->b) < 1.0f &&
              cos_tilt > 0.9f && throttle > THR_MIN;
    if (c->mode == ALT_HOLD || c->mode == ALT_RESUME) ok = ok && fabsf(c->target_v - e->v) < 0.3f;
    if (c->mode == ALT_LAND) ok = ok && e->v < -0.2f;
    if (c->mode == ALT_LAND_LEVEL || c->mode == ALT_LAND_BLIND) ok = false;
    if (!ok) return;
    if (c->learned_s <= 0.0f) c->hover = throttle;
    c->learned_s += dt;
    c->hover += (throttle - c->hover) * constrainf(dt / 2.0f, 0.0f, 1.0f);
}

void alt_ctrl_start(alt_ctrl_t *c, alt_mode_t mode, const alt_est_t *e, float stick)
{
    /* Wechsel zwischen Halten und Landen: Integrator behalten */
    if (c->mode != ALT_HOLD && c->mode != ALT_LAND && c->mode != ALT_RESUME) c->i_thr = hover_guess(c);
    c->hover_ref = hover_guess(c);
    c->mode = mode;
    c->target_h = e->h + 0.4f * e->v;                  /* Bremsweg, sonst pendelt sie zurueck */
    c->target_v = (mode == ALT_RESUME) ? e->v : 0.0f;
    c->stick_ref = stick;
    c->land_s = 0.0f;
    c->land_v = e->v;
    c->land_a = 0.0f;
    c->blend = 0.0f;
    c->near_ground = false;
    c->clear_s = 0.0f;
    c->cap = THR_MAX;
}

void alt_ctrl_stop(alt_ctrl_t *c)
{
    if (c->mode != ALT_OFF && c->mode != ALT_LAND_LEVEL) c->blend = 1.0f;
    c->mode = ALT_OFF;
    c->land_s = 0.0f;
}

/* Stick relativ zur Stellung beim Einschalten: unveraendert = Hoehe halten.
 * So springt das Gas auch beim Ausschalten kaum. */
static float stick_climb(const alt_ctrl_t *c, float stick, float climb_max)
{
    const float d = stick - c->stick_ref;
    if (fabsf(d) <= STICK_DEADBAND) return 0.0f;
    const float room = (d > 0.0f ? 1.0f - c->stick_ref : c->stick_ref) - STICK_DEADBAND;
    const float x = (fabsf(d) - STICK_DEADBAND) / maxf(room, 0.1f);
    return constrainf(d > 0.0f ? x : -x, -1.0f, 1.0f) * climb_max;
}

static float landing_speed(const alt_config_t *cfg, float h)
{
    const float k = constrainf((h - 5.0f) / 3.0f, 0.0f, 1.0f);
    return cfg->land_speed + k * (maxf(cfg->land_speed_high, cfg->land_speed) - cfg->land_speed);
}

float alt_ctrl_step(alt_ctrl_t *c, const alt_config_t *cfg, const alt_est_t *e,
                    float stick, float cos_tilt, float dt)
{
    if (c->mode == ALT_OFF) {
        if (c->blend > 0.0f) {
            c->blend = maxf(0.0f, c->blend - dt / BLEND_S);
            return c->blend * c->out + (1.0f - c->blend) * stick;
        }
        return c->out = stick;
    }
    if (c->mode == ALT_LAND_LEVEL) return c->out = stick;
    if (c->mode == ALT_LAND_BLIND) return c->out;      /* beim Ausfall festgelegt */

    float v_sp;
    if (c->mode == ALT_LAND) {
        v_sp = -landing_speed(cfg, e->h);
        c->target_h = e->h;                            /* letzte bekannte Hoehe */
    } else {
        const float climb = (c->mode == ALT_HOLD) ? stick_climb(c, stick, cfg->climb_max) : 0.0f;
        c->target_h += climb * dt;
        /* Ziel nie weit von der Drohne weglaufen lassen (z. B. am Boden) */
        c->target_h = constrainf(c->target_h, e->h - 1.0f, e->h + 1.0f);
        v_sp = climb + cfg->kp_h * (c->target_h - e->h);
        v_sp = constrainf(v_sp, -1.5f * cfg->climb_max, 1.5f * cfg->climb_max);
    }
    if (c->mode == ALT_LAND && e->v < -0.2f && fabsf(c->target_v - e->v) < 0.3f) {
        /* sinkt gleichmaessig: der Integrator entspricht dem Schwebegas (Akku, Gewicht) */
        c->hover_ref += (c->i_thr - c->hover_ref) * dt;
    }
    /* Sollgeschwindigkeit hoechstens mit 2 m/s^2 aendern */
    c->target_v += constrainf(v_sp - c->target_v, -2.0f * dt, 2.0f * dt);

    /* Letzte Zentimeter: Das Barometer springt dort um Meter. Ohne Obergrenze gab der Regler Gas und die
     * Drohne sprang wieder hoch. Jetzt nie mehr als das Schwebegas, und steht sie, dann immer weniger. */
    if (c->mode == ALT_LAND) {
        if (e->gated && e->deep_s > 0.04f) {               /* nicht nur ein einzelner Ausreisser */
            if (!c->near_ground) { c->cap = c->hover_ref; c->near_s = 0.0f; }
            c->near_ground = true;
            c->clear_s = 0.0f;
        } else if (c->near_ground && !e->gated) {
            c->clear_s += (e->trust_s > 0.0f) ? 10.0f : dt;   /* neu gesetzt: Bodennaehe war falsch */
            if (c->clear_s > 1.0f) { c->near_ground = false; c->cap = THR_MAX; }
        }
        if (c->near_ground) {
            /* Beschleunigt sie bei sinkendem Gas nicht nach unten, steht sie: Gas immer mehr weg */
            c->near_s += dt;
            const bool stands = c->near_s > 0.7f && c->land_a > -0.5f && (e->v > -1.2f || c->near_s > 2.0f);
            if (e->v > -0.2f || stands) c->cap -= 0.25f * c->hover_ref * dt;
            else if (c->land_a < -0.7f) c->cap += 0.25f * c->hover_ref * dt;
            c->cap = constrainf(c->cap, THR_MIN, c->hover_ref);
            c->i_thr = minf(c->i_thr, c->cap);
        }
    }

    const float err = c->target_v - e->v;
    float u = c->i_thr + cfg->kp_v * err;
    const bool sat = (u > THR_MAX && err > 0.0f) || (u < THR_MIN && err < 0.0f);
    if (!sat) c->i_thr = constrainf(c->i_thr + cfg->ki_v * err * dt, 0.0f, THR_MAX);

    if (cos_tilt < 0.3f) u = THR_MIN;                  /* fast auf der Seite oder kopfueber: zuerst aufrichten */
    else u = minf(u, c->mode == ALT_LAND ? c->cap : THR_MAX) / sqrtf(maxf(cos_tilt, 0.5f));
    return c->out = constrainf(u, THR_MIN, THR_MAX);
}

#define PICKUP_BAND    0.04f

bool alt_ctrl_pickup(const alt_ctrl_t *c, const alt_est_t *e, float stick)
{
    return c->mode == ALT_RESUME && fabsf(e->v) < 0.3f && fabsf(stick - c->i_thr) < PICKUP_BAND;
}

bool alt_ctrl_landed(alt_ctrl_t *c, const alt_est_t *e, float acc_up, float dt)
{
    if (c->mode != ALT_LAND) return false;
    /* Gas deutlich unter dem Schwebegas (Schub < 75 % des Gewichts) und trotzdem keine
     * Beschleunigung nach unten: das geht in der Luft erst bei sehr schnellem Sinken, wo der
     * Luftwiderstand hilft. Bei langsamem Sinken traegt also der Boden. Die Hoehe wird nicht verwendet, weil das
     * Barometer am Boden durch den Propellerwind falsch misst und das Gelaende unbekannt ist. */
    const float k = constrainf(dt / 0.3f, 0.0f, 1.0f);
    c->land_v += (e->v - c->land_v) * k;
    c->land_a += (acc_up - e->b - c->land_a) * k;
    const bool contact = c->thr_lpf < 0.85f * c->hover_ref && fabsf(c->land_v) < 1.5f && fabsf(c->land_a) < LAND_ACC_TOL;
    /* kurze Stoerungen (Vibration, Boe auf dem Barometer) verlaengern nur, statt neu zu beginnen */
    c->land_s = contact ? c->land_s + dt : maxf(0.0f, c->land_s - 2.0f * dt);
    return c->land_s >= (c->near_ground ? LAND_TIME_NEAR_S : LAND_TIME_S);
}
