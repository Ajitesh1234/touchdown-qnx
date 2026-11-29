/* booster.h - portable planar vertical-landing booster model + landing controller.
 * Pure C, no QNX calls, so the same code builds on the host for testing.
 * Educational simulation only. Not flight software.
 *
 * Frame: x = horizontal (m), z = altitude (m). theta = tilt from vertical (rad),
 * positive tilts the thrust toward +x. gimbal > 0 produces positive angular accel.
 */
#ifndef BOOSTER_H
#define BOOSTER_H
#include <math.h>

#define B_G          9.81
#define B_DRY_MASS   22000.0   /* kg */
#define B_FUEL_MAX    3000.0   /* kg */
#define B_TMAX      600000.0   /* N, full thrust (about 2.4 g at full tanks) */
#define B_THR_MIN        0.30  /* engine cannot throttle below this (hoverslam) */
#define B_ISP_VE      3000.0   /* effective exhaust velocity m/s (isp ~ 305 s) */
#define B_LEVER          10.0  /* m, engine to centre of gravity */
#define B_INERTIA   1.5e6      /* kg m^2 */
#define B_GIMBAL_MAX     0.14  /* rad, about 8 degrees */
#define B_GIMBAL_RATE    0.6   /* rad/s actuator slew limit */
#define B_THR_RATE       1.5   /* throttle units per second slew limit */

typedef struct {
    double x, z, vx, vz;       /* position / velocity */
    double theta, omega;       /* tilt, tilt rate */
    double fuel;               /* kg */
    double throttle, gimbal;   /* actual actuator state (after slew limits) */
    int    landed;             /* 0 flying, 1 safe landing, 2 crashed */
    double t;                  /* sim time, s */
} booster_t;

typedef struct { double throttle, gimbal; } cmd_t;

typedef struct {                 /* what the sensors report (could be corrupted) */
    double x, z, vx, vz, theta, omega;
} meas_t;

static inline double b_clamp(double v, double lo, double hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline void booster_init(booster_t *b, double x0, double z0, double vz0) {
    b->x = x0; b->z = z0; b->vx = 0; b->vz = vz0;
    b->theta = 0; b->omega = 0;
    b->fuel = B_FUEL_MAX; b->throttle = 0; b->gimbal = 0;
    b->landed = 0; b->t = 0;
}

static inline void booster_measure(const booster_t *b, meas_t *m) {
    m->x = b->x; m->z = b->z; m->vx = b->vx; m->vz = b->vz;
    m->theta = b->theta; m->omega = b->omega;
}

/* Advance the physics by dt seconds given a command. Semi-implicit Euler. */
static inline void booster_step(booster_t *b, const cmd_t *c, double dt) {
    if (b->landed) return;

    /* actuators: slew-limited, engine can be off (0) or throttled MIN..1 */
    double tc = b_clamp(c->throttle, 0.0, 1.0);
    if (tc > 0.0 && tc < B_THR_MIN) tc = B_THR_MIN;
    if (b->fuel <= 0.0) tc = 0.0;
    double dth = b_clamp(tc - b->throttle, -B_THR_RATE * dt, B_THR_RATE * dt);
    b->throttle += dth;
    double gc = b_clamp(c->gimbal, -B_GIMBAL_MAX, B_GIMBAL_MAX);
    double dg = b_clamp(gc - b->gimbal, -B_GIMBAL_RATE * dt, B_GIMBAL_RATE * dt);
    b->gimbal += dg;

    double mass = B_DRY_MASS + b->fuel;
    double T = b->throttle * B_TMAX;
    double ax = T * sin(b->theta) / mass;
    double az = T * cos(b->theta) / mass - B_G;
    double alpha = T * B_LEVER * sin(b->gimbal) / B_INERTIA;

    b->vx += ax * dt;  b->vz += az * dt;  b->omega += alpha * dt;
    b->x  += b->vx * dt; b->z += b->vz * dt; b->theta += b->omega * dt;
    b->fuel -= (T / B_ISP_VE) * dt;
    if (b->fuel < 0) b->fuel = 0;
    b->t += dt;

    if (b->z <= 0.0) {
        b->z = 0.0;
        int soft = (fabs(b->vz) < 4.0) && (fabs(b->vx) < 2.0) &&
                   (fabs(b->theta) < 0.15) && (fabs(b->x) < 30.0);
        b->landed = soft ? 1 : 2;
    }
}

/* Landing controller. Stateless: all inputs in meas, output in cmd. */
static inline void ctrl_step(const meas_t *m, cmd_t *c) {
    /* vertical: follow a braking-curve descent speed, with a soft floor near ground */
    const double a_des = 8.0;                           /* planned decel, m/s^2 */
    double h = m->z > 0 ? m->z : 0;
    double vz_des = -sqrt(2.0 * a_des * h) * 0.85;
    if (vz_des > -1.5 && h < 40.0) vz_des = -1.5;       /* touch down gently */
    if (h > 40.0 && vz_des > -1.5) vz_des = -1.5;
    double acc_cmd = B_G + 4.0 * (vz_des - m->vz);      /* m/s^2 of vertical accel needed */
    double mass_est = B_DRY_MASS + 1500.0;              /* controller does not know fuel exactly */
    double thr = acc_cmd * mass_est / (B_TMAX * cos(m->theta > 1.0 || m->theta < -1.0 ? 1.0 : m->theta));
    c->throttle = b_clamp(thr, 0.0, 1.0);

    /* lateral: steer tilt target from position error, then gimbal to hold the tilt */
    double vx_des = b_clamp(-0.15 * m->x, -12.0, 12.0);
    double th_t = b_clamp(0.06 * (vx_des - m->vx), -0.15, 0.15);
    c->gimbal = b_clamp(1.6 * (th_t - m->theta) - 2.4 * m->omega, -B_GIMBAL_MAX, B_GIMBAL_MAX);
}

/* Independent backup controller: a different design from ctrl_step().
 *  - vertical: energy-based "stop height". Burn starts when the required deceleration
 *    v^2/(2h) reaches a threshold, then thrust follows the required deceleration (feed-forward)
 *    with a sink-rate trim near the ground. It does not track a velocity curve.
 *  - lateral: time-to-go guidance: tilt command from the lateral acceleration needed to null
 *    position and drift by touchdown.
 * Written separately from ctrl_step(); shares no code with it. */
/* tuning of the backup controller: lateral position gain, lateral velocity gain, ignition decel,
 * feed-forward gain, near-ground sink trim gain, touchdown sink target */
static double bk_p[6] = { 2.045, 6.387, 8.726, 1.013, 1.676, 1.940 };
static int backup_burning;                       /* latch: engine ignited (the only state this controller keeps) */
static inline void ctrl_backup_reset(void) { backup_burning = 0; }
static inline void ctrl_backup_step(const meas_t *m, cmd_t *c) {
    const double vt = bk_p[5];                   /* touchdown sink-rate target, m/s */
    double h = m->z > 1.0 ? m->z : 1.0;
    double sink = -m->vz;                        /* positive when descending */
    double a_req = 0.0;
    if (sink > vt) a_req = (sink * sink - vt * vt) / (2.0 * h);   /* decel needed to reach vt at the ground */
    if (a_req > bk_p[2]) backup_burning = 1;     /* ignite when the stop height is reached */
    if (sink < 0.2) backup_burning = 0;          /* climbing or stopped: engine off */
    double mass_est = B_DRY_MASS + 1200.0;
    double thr = 0.0;
    if (backup_burning) {
        double trim = (h < 60.0) ? bk_p[4] * (sink - vt) : 0.0;     /* sink-rate trim near the ground */
        double a_up = B_G + bk_p[3] * a_req + trim;                 /* feed-forward on required decel */
        double ct = cos(m->theta > 1.0 || m->theta < -1.0 ? 1.0 : m->theta);
        thr = a_up * mass_est / (B_TMAX * ct);
    }
    c->throttle = b_clamp(thr, 0.0, 1.0);

    double tgo = h / (sink > 5.0 ? sink : 5.0);
    if (tgo < 2.0) tgo = 2.0;
    double ax = -(bk_p[0] * m->x / (tgo * tgo) + bk_p[1] * m->vx / tgo);  /* accel to null x and vx at touchdown */
    double th_c = b_clamp(ax / B_G, -0.15, 0.15);
    c->gimbal = b_clamp(2.0 * (th_c - m->theta) - 3.0 * m->omega, -B_GIMBAL_MAX, B_GIMBAL_MAX);
}

/* Safety envelope, judged from the vehicle state only (independent of both controllers).
 * Returns 0 if inside the envelope, else a reason code. */
enum { ENV_OK = 0, ENV_CLIMBING = 1, ENV_TILT = 2, ENV_CANNOT_STOP = 3 };
static inline int envelope_check(const meas_t *m) {
    if (m->z > 30.0 && m->vz > 3.0) return ENV_CLIMBING;              /* a landing vehicle should not climb */
    if (fabs(m->theta) > 0.5) return ENV_TILT;                        /* tilt beyond recovery */
    double sink = -m->vz;
    if (sink > 20.0 && m->z > 20.0 && (sink * sink) / (2.0 * m->z) > 9.5)
        return ENV_CANNOT_STOP;                                       /* needs more decel than we can safely give */
    return ENV_OK;
}
#endif
