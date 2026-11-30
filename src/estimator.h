/* estimator.h - per-axis fixed-gain 2-state filter (the steady-state form of a constant-velocity Kalman filter)
 * that fuses a noisy position-like and velocity-like measurement. Three axes: altitude, lateral, tilt.
 * Coasts (predict only) when a packet is missing or rejected. Educational; gains tuned on the simulated noise. */
#ifndef ESTIMATOR_H
#define ESTIMATOR_H
#include "booster.h"

typedef struct { int init; double p[3], v[3]; } est_t;
static const double EST_AP[3] = { 0.30, 0.30, 0.50 };   /* position gain */
static const double EST_AV[3] = { 0.60, 0.60, 0.40 };   /* velocity gain */
static const double EST_BP[3] = { 0.001, 0.001, 0.005 }; /* velocity correction from position innovation, times innovation/dt */

/* m == NULL: no valid measurement this cycle (coast). out receives the estimate. Returns 0 if not yet initialised. */
static inline int est_update(est_t *e, const meas_t *m, double dt, meas_t *out) {
    if (!e->init) {
        if (!m) return 0;
        e->p[0] = m->z; e->v[0] = m->vz; e->p[1] = m->x; e->v[1] = m->vx; e->p[2] = m->theta; e->v[2] = m->omega;
        e->init = 1;
    } else {
        double zp[3], zv[3];
        if (m) { zp[0] = m->z; zv[0] = m->vz; zp[1] = m->x; zv[1] = m->vx; zp[2] = m->theta; zv[2] = m->omega; }
        for (int i = 0; i < 3; i++) {
            double pp = e->p[i] + e->v[i] * dt;
            if (m) {
                double r = zp[i] - pp;
                e->p[i] = pp + EST_AP[i] * r;
                e->v[i] += EST_AV[i] * (zv[i] - e->v[i]) + EST_BP[i] * r / dt;
            } else e->p[i] = pp;
        }
    }
    out->z = e->p[0]; out->vz = e->v[0]; out->x = e->p[1]; out->vx = e->v[1]; out->theta = e->p[2]; out->omega = e->v[2];
    return 1;
}
#endif
