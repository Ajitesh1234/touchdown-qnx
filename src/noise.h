/* noise.h - synthetic sensor model used by the sim: Gaussian noise, a slowly drifting gyro bias and packet dropouts.
 * The values are illustrative, not taken from a real sensor datasheet. */
#ifndef NOISE_H
#define NOISE_H
#include "booster.h"
#include "pkt.h"
#define NZ_SIGMA   0.40    /* altitude (baro/radar), m */
#define NVZ_SIGMA  0.10    /* vertical speed, m/s */
#define NX_SIGMA   0.60    /* lateral position, m */
#define NVX_SIGMA  0.10    /* lateral speed, m/s */
#define NTH_SIGMA  0.0020  /* tilt, rad */
#define NOM_SIGMA  0.0030  /* gyro rate, rad/s */
#define GYRO_WALK  0.0004  /* gyro bias random walk, rad/s per sqrt(s) */
#define DROPOUT_P  0.01    /* probability a sensor packet is lost */
static double g_noise_scale = 1.0, g_dropout_p = DROPOUT_P;   /* experiment knobs (env TD_NOISE, TD_DROPOUT) */
typedef struct { rng_t r; double gyro_bias; } sensor_t;
static inline void sensor_init(sensor_t *s, uint32_t seed) { s->r.s = seed; s->gyro_bias = 0.002; }
/* Returns 1 if the packet is delivered, 0 if it dropped out. dt = time since the previous call. */
static inline int sensor_read(sensor_t *s, const meas_t *truth, double dt, meas_t *out) {
    s->gyro_bias += GYRO_WALK * sqrt(dt) * rng_g(&s->r);
    if (rng_u(&s->r) < g_dropout_p) return 0;
    out->z = truth->z + g_noise_scale * NZ_SIGMA * rng_g(&s->r);
    out->vz = truth->vz + g_noise_scale * NVZ_SIGMA * rng_g(&s->r);
    out->x = truth->x + g_noise_scale * NX_SIGMA * rng_g(&s->r);
    out->vx = truth->vx + g_noise_scale * NVX_SIGMA * rng_g(&s->r);
    out->theta = truth->theta + g_noise_scale * NTH_SIGMA * rng_g(&s->r);
    out->omega = truth->omega + s->gyro_bias + g_noise_scale * NOM_SIGMA * rng_g(&s->r);
    return 1;
}
#endif
