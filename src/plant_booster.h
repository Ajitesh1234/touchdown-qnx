/* plant_booster.h - adapts the original booster model (booster.h, noise.h, estimator.h, all unchanged) to plant.h.
 * No behaviour change: every function here forwards to the original code. */
#ifndef PLANT_BOOSTER_H
#define PLANT_BOOSTER_H
#include <stdlib.h>
#include <stdio.h>
#include "booster.h"
#include "pkt.h"
#include "noise.h"
#include "estimator.h"

#define PLANT_NAME        "booster"
#define PLANT_T_MAX       120.0                 /* sim seconds before TIMEOUT */
#define PLANT_SCN_DEFAULT { 120.0, 1500.0, -80.0 }
#define PLANT_START_FMT   "x%.0f,z%.0f,vz%.0f"
#define PLANT_CSV_SCN     "x0,z0,vz0"
#define PLANT_CSV_SCN_FMT "%.1f,%.1f,%.1f"
#define PLANT_CSV_FINAL   "touchdown_vz"
#define PLANT_FAULT_T0    4.0                   /* faults are injected at a random time in [T0, T0 + SPAN] */
#define PLANT_FAULT_SPAN  8.0
#define PLANT_MONITOR_ALWAYS 0                  /* 0: the monitor stops watching once the backup is in command */
#define PLANT_CHANNELS    "\"x\",\"z\",\"vx\",\"vz\",\"theta\",\"throttle\",\"gimbal\",\"fuel\""
#define PLANT_SAMPLE_FMT  "[%.3f,%.1f,%.1f,%.2f,%.2f,%.4f,%.3f,%.4f,%.0f,%d]"

typedef booster_t plant_t;
/* cmd_t, meas_t come from booster.h; est_t from estimator.h; sensor_t from noise.h */

static inline void plant_init(plant_t *p, const double s[3]) { booster_init(p, s[0], s[1], s[2]); }
static inline void plant_measure(const plant_t *p, meas_t *m) { booster_measure(p, m); }
/* The actuator driver rejects non-numbers and keeps the last actuator position (the instrument plant does the same).
 * Finite commands go through unchanged. */
static inline void plant_step(plant_t *p, const cmd_t *c, double dt) {
    cmd_t s = *c;
    if (!isfinite(s.throttle)) s.throttle = p->throttle;
    if (!isfinite(s.gimbal)) s.gimbal = p->gimbal;
    booster_step(p, &s, dt);
}

static inline void ctrl_primary(const meas_t *m, cmd_t *c) { ctrl_step(m, c); }

static inline int plant_envelope(const meas_t *m) { return envelope_check(m); }
static inline const char *plant_env_text(int code) {
    return code == ENV_CLIMBING ? "vehicle outside safety envelope (climbing)"
         : code == ENV_TILT ? "vehicle outside safety envelope (tilt)"
         : "vehicle outside safety envelope (cannot stop in time)";
}
/* A falling booster has no "stop" state: the only useful response to any trip is a better controller. */
static inline int plant_safe_action(int reason, const meas_t *m) { (void)reason; (void)m; return PSA_BACKUP; }
static inline void plant_safe_cmd(plant_t *p, int safe, cmd_t *c) { (void)p; (void)safe; c->throttle = 0; c->gimbal = 0; }

static inline void plant_cmd_bug(cmd_t *c) { c->throttle = 0.0; c->gimbal = 0.0; }   /* silent bug: commands zero thrust */
static inline int plant_cmd_finite(const cmd_t *c) { return isfinite(c->throttle) && isfinite(c->gimbal); }
static inline void plant_cmd_nan(cmd_t *c) { c->throttle = NAN; c->gimbal = NAN; }   /* a controller emitting non-numbers */
/* The backup in command is itself failing and there is no controller left. A falling booster has no safe state: nothing to do but restart it. */
static inline int plant_backup_failed_action(int reason, const meas_t *m) { (void)reason; (void)m; return PSA_BACKUP; }

static inline void plant_sample(const plant_t *p, float c[8]) {
    c[0] = p->x; c[1] = p->z; c[2] = p->vx; c[3] = p->vz; c[4] = p->theta; c[5] = p->throttle; c[6] = p->gimbal; c[7] = p->fuel;
}
static inline const char *plant_outcome(int code) { return code == 1 ? "LANDED" : (code == 2 ? "CRASHED" : "TIMEOUT"); }
static inline void plant_status(const plant_t *p, char *buf, size_t n) {
    snprintf(buf, n, "z=%7.1f x=%6.1f vz=%6.1f vx=%5.1f th=%6.3f thr=%4.2f fuel=%5.0f",
             p->z, p->x, p->vz, p->vx, p->theta, p->throttle, p->fuel);
}
static inline void plant_result_text(const plant_t *p, char *buf, size_t n) { snprintf(buf, n, "vz=%.2f vx=%.2f x=%.1f", p->vz, p->vx, p->x); }
static inline void plant_result_json(const plant_t *p, char *buf, size_t n) { snprintf(buf, n, "\"vz\":%.2f,\"vx\":%.2f,\"x\":%.1f", p->vz, p->vx, p->x); }
static inline double plant_final(const plant_t *p) { return p->vz; }

/* bench scenarios: same draws, same order as before the refactor, so paired comparisons are unchanged */
static inline void plant_bench_scenario(unsigned *seed, double scn[3], double *at) {
    scn[0] = -100 + 200.0 * (rand_r(seed) % 1000) / 1000.0;
    scn[1] = 1200 + 600.0 * (rand_r(seed) % 1000) / 1000.0;
    scn[2] = -60 - 40.0 * (rand_r(seed) % 1000) / 1000.0;
    *at = PLANT_FAULT_T0 + PLANT_FAULT_SPAN * (rand_r(seed) % 1000) / 1000.0;
}
#endif
