/* instrument.h - second plant: a single-axis instrument inserted into a compliant tissue block (educational model).
 *
 * EDUCATIONAL SIMULATION ONLY. Not a medical device, not clinical software, no certification claim.
 * All numbers (stiffness, damping, force and depth limits, noise) are ILLUSTRATIVE values chosen for this
 * simulation. They are not measured tissue data and not taken from any real instrument.
 *
 * Units: mm, mm/s, N, s.  The tip moves along one axis. The tissue surface is at x = surf (unknown to the
 * controllers beyond a force reading). Contact force is a Kelvin-Voigt model:  F = k*pen + c*v  (pen = x - surf > 0),
 * clamped at 0 (tissue does not pull). The task: reach x = I_TARGET and hold, without damaging the tissue.
 *
 * Outcome codes (plant_t.landed): 0 running, 1 task COMPLETED, 2 tissue DAMAGE, 3 SAFE_STOP (safe action finished).
 *
 * The safe response differs from the booster's: a booster that has lost its controller has no state it can
 * simply stop in, but an instrument can stop or back out. The plant, not the monitor, defines that response.
 * In this model a monitor envelope trip selects RETRACT, and a lost heartbeat or non-finite command selects the
 * backup. A HOLD command is implemented in plant_safe_cmd but plant_safe_action never selects it. */
#ifndef INSTRUMENT_H
#define INSTRUMENT_H
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include "pkt.h"

#define I_V_MAX       10.0    /* mm/s actuator speed at command +-1 */
#define I_A_MAX       40.0    /* mm/s^2 actuator acceleration limit */
#define I_TARGET      30.0    /* mm target tip position (from a registration step the controllers trust) */
#define I_C           0.05    /* N s/mm tissue damping */
#define I_F_DAMAGE    5.0     /* N: tissue damaged above this force */
#define I_PEN_DAMAGE  15.0    /* mm: tissue damaged beyond this penetration */
#define I_BAND        0.5     /* mm: target band for completion */
#define I_VBAND       0.3     /* mm/s: tip counts as stopped below this speed */
#define I_DWELL       1.0     /* s: time in the band (or stopped, in a safe state) before the run ends */
#define I_ENV_FORCE   3.4     /* N: monitor envelope, filtered force */
#define I_ENV_DEPTH   2.5     /* mm: monitor envelope, beyond the target */
#define I_CLEAR       1.0     /* mm: RETRACT backs out until the tip is this far outside the tissue surface */

typedef struct {
    double x, v;                 /* tip position (mm) and actual speed (mm/s) */
    double surf, k;              /* scenario: tissue surface (mm) and stiffness (N/mm) */
    double force, peak_force, max_pen;
    double u;                    /* last applied normalised command (telemetry) */
    double dwell, safe_dwell;
    int    safe;                 /* 0 none, else PSA_HOLD / PSA_RETRACT (set by plant_safe_cmd) */
    int    landed;               /* outcome code, see above */
    double t;
} instr_t;
typedef instr_t plant_t;
typedef struct { double vel; } cmd_t;            /* normalised velocity command, -1..1 */
typedef struct { double x, v, f; } meas_t;       /* tip position, tip speed, contact force (what the sensors report) */

static inline double i_clamp(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

/* scn[0] = surface position (mm), scn[1] = stiffness (N/mm), scn[2] = start position (mm) */
static inline void plant_init(plant_t *p, const double s[3]) {
    p->x = s[2]; p->v = 0; p->surf = s[0]; p->k = s[1];
    p->force = p->peak_force = p->max_pen = p->u = p->dwell = p->safe_dwell = 0;
    p->safe = 0; p->landed = 0; p->t = 0;
}
static inline void plant_measure(const plant_t *p, meas_t *m) { m->x = p->x; m->v = p->v; m->f = p->force; }

static inline void plant_step(plant_t *p, const cmd_t *c, double dt) {
    if (p->landed) return;
    double u = isfinite(c->vel) ? i_clamp(c->vel, -1.0, 1.0) : 0.0;   /* the actuator driver rejects non-numbers */
    p->u = u;
    double dv = i_clamp(u * I_V_MAX - p->v, -I_A_MAX * dt, I_A_MAX * dt);
    p->v += dv;
    p->x += p->v * dt;
    if (p->x < 0.0) { p->x = 0.0; if (p->v < 0.0) p->v = 0.0; }        /* mechanical stop */
    double pen = p->x - p->surf;
    p->force = pen > 0.0 ? p->k * pen + I_C * p->v : 0.0;
    if (p->force < 0.0) p->force = 0.0;
    if (p->force > p->peak_force) p->peak_force = p->force;
    if (pen > p->max_pen) p->max_pen = pen;
    p->t += dt;

    if (p->force > I_F_DAMAGE || pen > I_PEN_DAMAGE) { p->landed = 2; return; }
    int still = fabs(p->v) < I_VBAND;
    if (p->safe) {                                   /* a safe action finishes when the tip is stopped (and, for RETRACT, clear of the tissue) */
        int ok = still && (p->safe == PSA_HOLD || pen < -I_CLEAR + 0.5);
        p->safe_dwell = ok ? p->safe_dwell + dt : 0.0;
        if (p->safe_dwell >= I_DWELL) p->landed = 3;
        return;
    }
    if (fabs(p->x - I_TARGET) < I_BAND && still) p->dwell += dt; else p->dwell = 0.0;
    if (p->dwell >= I_DWELL) p->landed = 1;
}

/* ---- sensors: noise and dropouts (illustrative values) ---- */
#define IX_SIGMA 0.05     /* mm */
#define IV_SIGMA 0.15     /* mm/s */
#define IF_SIGMA 0.08     /* N */
#define DROPOUT_P 0.01
static double g_noise_scale = 1.0, g_dropout_p = DROPOUT_P;   /* experiment knobs (env TD_NOISE, TD_DROPOUT) */
typedef struct { rng_t r; } sensor_t;
static inline void sensor_init(sensor_t *s, uint32_t seed) { s->r.s = seed; }
static inline int sensor_read(sensor_t *s, const meas_t *truth, double dt, meas_t *out) {
    (void)dt;
    if (rng_u(&s->r) < g_dropout_p) return 0;
    out->x = truth->x + g_noise_scale * IX_SIGMA * rng_g(&s->r);
    out->v = truth->v + g_noise_scale * IV_SIGMA * rng_g(&s->r);
    out->f = truth->f + g_noise_scale * IF_SIGMA * rng_g(&s->r);
    return 1;
}

/* ---- estimator: fixed-gain 2-state filter on position/speed, first-order filter on force. Coasts on a missing packet. ---- */
typedef struct { int init; double x, v, f; } est_t;
static inline int est_update(est_t *e, const meas_t *m, double dt, meas_t *out) {
    if (!e->init) {
        if (!m) return 0;
        e->x = m->x; e->v = m->v; e->f = m->f; e->init = 1;
    } else {
        double xp = e->x + e->v * dt;
        if (m) {
            double r = m->x - xp;
            e->x = xp + 0.5 * r;
            e->v += 0.5 * (m->v - e->v) + 0.002 * r / dt;
            e->f += 0.5 * (m->f - e->f);
        } else e->x = xp;
    }
    out->x = e->x; out->v = e->v; out->f = e->f;
    return 1;
}

/* ---- primary controller: position tracking with a slow-down on contact and a soft force ceiling ---- */
static inline void ctrl_primary(const meas_t *m, cmd_t *c) {
    double e = I_TARGET - m->x;
    double vmax = m->f > 0.3 ? 2.0 : 6.0;            /* mm/s: slow once the force sensor shows contact */
    double v = i_clamp(0.8 * e, -vmax, vmax);
    if (m->f > 2.8 && v > 0.0) v = 0.0;              /* do not push deeper above the soft force ceiling */
    c->vel = v / I_V_MAX;
}

/* ---- backup controller: a different design, written separately, shares no code with the primary.
 * Square-root braking profile toward the target (not a linear law), a contact latch that lowers the speed cap,
 * and a forward speed scaled by the remaining force headroom. It needs only the measurements, no history except
 * the contact latch. ---- */
static int ib_contact;
static inline void ctrl_backup_reset(void) { ib_contact = 0; }
static inline void ctrl_backup_step(const meas_t *m, cmd_t *c) {
    if (m->f > 0.6) ib_contact = 1;               /* contact latch (threshold well above the force noise) */
    double e = I_TARGET - m->x;
    double mag = fabs(e);
    double vd = 0.6 * sqrt(3.0 * mag);               /* braking profile: decelerates as 1.5 mm/s^2 would, with margin */
    if (1.2 * mag < vd) vd = 1.2 * mag;              /* linear very near the target, so sensor noise is not amplified */
    if (e < 0.0) vd = -vd;
    double cap = ib_contact ? 1.5 : 5.0;
    vd = i_clamp(vd, -cap, cap);
    if (vd > 0.0) {
        double head = i_clamp((2.7 - m->f) / 2.7, 0.0, 1.0);
        vd *= head;
    }
    c->vel = vd / I_V_MAX;
}

/* ---- safety envelope, judged from the filtered state only: never compares the two controllers ---- */
enum { ENV_OK = 0, ENV_FORCE = 1, ENV_DEPTH = 2 };
static inline int plant_envelope(const meas_t *m) {
    if (m->f > I_ENV_FORCE) return ENV_FORCE;
    if (m->x > I_TARGET + I_ENV_DEPTH) return ENV_DEPTH;
    return ENV_OK;
}
static inline const char *plant_env_text(int code) {
    return code == ENV_FORCE ? "tool force above limit (envelope)" : "tool beyond depth limit (envelope)";
}
/* The plant defines the safe response. A lost controller: let the backup finish the task. A state-envelope trip: retract. */
static inline int plant_safe_action(int reason, const meas_t *m) {
    (void)m;
    if (reason == REASON_HEARTBEAT || reason == REASON_NONFINITE) return PSA_BACKUP;
    return PSA_RETRACT;
}
/* HOLD: command zero speed (implemented, but never selected by plant_safe_action). RETRACT: back out slowly until the tip is I_CLEAR outside the tissue, then stop.
 * Simulation shortcut: the safe-state logic here uses the true tip and surface positions (a plant-side driver that
 * owns its own position and contact sensing). It does not depend on either controller. */
static inline void plant_safe_cmd(plant_t *p, int safe, cmd_t *c) {
    p->safe = safe;
    if (safe == PSA_RETRACT) c->vel = (p->x - p->surf > -I_CLEAR) ? -0.3 : 0.0;
    else c->vel = 0.0;
}

static inline void plant_cmd_bug(cmd_t *c) { c->vel = 1.0; }   /* silent bug: drives forward at full speed */
static inline int plant_cmd_finite(const cmd_t *c) { return isfinite(c->vel); }
static inline void plant_cmd_nan(cmd_t *c) { c->vel = NAN; }   /* a controller emitting non-numbers (plant_step rejects them) */
/* The backup in command is itself failing and there is no controller left: a safe state exists, so back the tip out. */
static inline int plant_backup_failed_action(int reason, const meas_t *m) { (void)reason; (void)m; return PSA_RETRACT; }

#define PLANT_NAME        "instrument"
#define PLANT_T_MAX       40.0
#define PLANT_SCN_DEFAULT { 24.0, 0.24, 0.0 }
#define PLANT_START_FMT   "surf%.1f,k%.2f,x0=%.1f"
#define PLANT_CSV_SCN     "surface_mm,stiffness_n_mm,start_mm"
#define PLANT_CSV_SCN_FMT "%.2f,%.3f,%.2f"
#define PLANT_CSV_FINAL   "peak_force_n"
#define PLANT_FAULT_T0    3.0
#define PLANT_FAULT_SPAN  5.0
#define PLANT_MONITOR_ALWAYS 1                          /* the envelope stays armed even when the backup is in command */
#define PLANT_CHANNELS    "\"tip_mm\",\"surface_mm\",\"speed_mm_s\",\"force_n\",\"penetration_mm\",\"cmd\",\"safe_state\",\"peak_force_n\""
#define PLANT_SAMPLE_FMT  "[%.3f,%.2f,%.2f,%.2f,%.3f,%.2f,%.3f,%.0f,%.3f,%d]"

static inline void plant_sample(const plant_t *p, float c[8]) {
    c[0] = p->x; c[1] = p->surf; c[2] = p->v; c[3] = p->force; c[4] = p->x > p->surf ? p->x - p->surf : 0.0;
    c[5] = p->u; c[6] = p->safe; c[7] = p->peak_force;
}
static inline const char *plant_outcome(int code) {
    return code == 1 ? "COMPLETED" : (code == 2 ? "DAMAGE" : (code == 3 ? "SAFE_STOP" : "TIMEOUT"));
}
static inline void plant_status(const plant_t *p, char *buf, size_t n) {
    snprintf(buf, n, "tip=%6.2f surf=%5.1f v=%6.2f F=%5.2f pen=%5.2f", p->x, p->surf, p->v, p->force, p->x > p->surf ? p->x - p->surf : 0.0);
}
static inline void plant_result_text(const plant_t *p, char *buf, size_t n) {
    snprintf(buf, n, "tip=%.2f pen_max=%.2f peak_force=%.2f", p->x, p->max_pen, p->peak_force);
}
static inline void plant_result_json(const plant_t *p, char *buf, size_t n) {
    snprintf(buf, n, "\"tip_mm\":%.2f,\"max_pen_mm\":%.2f,\"peak_force_n\":%.2f", p->x, p->max_pen, p->peak_force);
}
static inline double plant_final(const plant_t *p) { return p->peak_force; }

/* bench scenarios: tissue surface, stiffness, start position, and the fault time */
static inline void plant_bench_scenario(unsigned *seed, double scn[3], double *at) {
    scn[0] = 21.0 + 6.0 * (rand_r(seed) % 1000) / 1000.0;
    scn[1] = 0.20 + 0.08 * (rand_r(seed) % 1000) / 1000.0;
    scn[2] = 0.0 + 2.0 * (rand_r(seed) % 1000) / 1000.0;
    *at = PLANT_FAULT_T0 + PLANT_FAULT_SPAN * (rand_r(seed) % 1000) / 1000.0;
}
#endif
