/* rocket_rm.c - QNX resource manager that presents the simulated booster's hardware as device files:
 *     /dev/rocket/imu      read():  one imu_packet_t (noisy sensors, may drop out), sequence + timestamp + CRC-32
 *     /dev/rocket/gimbal   write(): one gimbal_packet_t (throttle, gimbal angle) or the text "throttle gimbal"
 *     devctl(DCMD_ROCKET_GET_STATE / DCMD_ROCKET_RESET) on either node: counters and ground truth / start a new descent
 * The plant is advanced lazily: every request first steps the physics forward to the current monotonic time at
 * 1 kHz, so no thread or timer is needed. Clients use only open/read/write/devctl, exactly as they would for a real driver.
 * Hardening (fail closed: if a step below cannot be applied the manager refuses to start): runs at a fixed real-time priority (SCHED_FIFO) so CPU hogs at ordinary priority cannot delay a device read, and after it
 * has attached its path names it permanently gives up every procmgr ability (procmgr_ability + PROCMGR_AOP_LOCK): a bug or a hostile
 * packet can no longer be turned into new privileged operations (spawning, mapping device memory, setting clocks, ...).
 * Build:  build.bat rocket_rm -lm     Educational simulation only. Not flight software. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <stdint.h>
#include <time.h>
#include <math.h>
#include <ctype.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <sys/iofunc.h>
#include <sys/dispatch.h>
#include <sys/procmgr.h>
#include <sys/neutrino.h>
#include <sched.h>
#include <pthread.h>
#include "rocket_dev.h"
#include "noise.h"

static booster_t plant;
static cmd_t cmd;                       /* last accepted command */
static sensor_t sensor;
static int started;
static int64_t t_last_ns;
static uint32_t imu_seq, last_gimbal_seq;
static rocket_state_t st;

static int64_t now_ns(void) { struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec; }

static void plant_reset(double x0, double z0, double vz0) {
    booster_init(&plant, x0, z0, vz0);
    cmd.throttle = 0; cmd.gimbal = 0;
    sensor_init(&sensor, 20241130u);
    started = 1; t_last_ns = now_ns();
    imu_seq = 0; last_gimbal_seq = 0;
    memset(&st, 0, sizeof st);
}

/* Step the physics to "now" in 1 ms steps (at most 200 ms of catch-up per request). */
static void plant_advance(void) {
    if (!started) plant_reset(120.0, 1500.0, -80.0);
    int64_t n = now_ns();
    int steps = (int)((n - t_last_ns) / 1000000LL);
    if (steps > 200) { steps = 200; t_last_ns = n - 200 * 1000000LL; }
    for (int i = 0; i < steps && !plant.landed; i++) booster_step(&plant, &cmd, 0.001);
    t_last_ns += (int64_t)steps * 1000000LL;
}

static void fill_state(rocket_state_t *o) {
    st.landed = plant.landed; st.t = plant.t; st.z = plant.z; st.x = plant.x; st.vz = plant.vz; st.vx = plant.vx;
    st.theta = plant.theta; st.fuel = plant.fuel; st.throttle = plant.throttle; st.gimbal = plant.gimbal;
    *o = st;
}


/* ---- command and reset validation. A CRC proves the bytes arrived intact, not that the numbers are sane:
 * a correctly sealed NaN passes the CRC, and b_clamp(NaN) returns NaN, which would poison the physics. ---- */
#define CMD_MAX_AGE_NS    100000000LL   /* a command stamped more than 100 ms ago is stale */
#define CMD_MAX_AHEAD_NS   50000000LL   /* ... and one stamped more than 50 ms in the future is bogus */
#define RESET_X_MAX     1000.0
#define RESET_Z_MIN       10.0
#define RESET_Z_MAX     5000.0
#define RESET_VZ_MIN    -300.0

static int cmd_values_ok(double th, double gi) {
    return isfinite(th) && isfinite(gi) && th >= 0.0 && th <= 1.0 && gi >= -B_GIMBAL_MAX && gi <= B_GIMBAL_MAX;
}
static int reset_ok(const rocket_reset_t *r) {
    return isfinite(r->x0) && isfinite(r->z0) && isfinite(r->vz0) &&
           fabs(r->x0) <= RESET_X_MAX && r->z0 >= RESET_Z_MIN && r->z0 <= RESET_Z_MAX && r->vz0 >= RESET_VZ_MIN && r->vz0 <= 0.0;
}
/* strict text parse: exactly two numbers, optional surrounding whitespace, nothing else ("0.6 0.02\n" yes; "0.6 0.02 x" no) */
static int parse_text_cmd(const char *buf, double *th, double *gi) {
    char *e; const char *s = buf;
    errno = 0; *th = strtod(s, &e);  if (e == s || errno) return -1;
    s = e; errno = 0; *gi = strtod(s, &e);  if (e == s || errno) return -1;
    while (isspace((unsigned char)*e)) e++;
    return *e == 0 ? 0 : -1;
}

/* ---- real-time priority and privilege lock-down ---- */
#define RM_PRIO 40      /* above ordinary processes (10), below the touchdown sim and monitor (60, 56) */

/* Fail closed: if a hardening step cannot be applied, the resource manager refuses to start instead of serving in a weaker state. */
static int rm_set_priority(void) {
    struct sched_param sp; memset(&sp, 0, sizeof sp);
    sp.sched_priority = RM_PRIO;
    int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (rc != 0) { printf("rocket_rm: ERROR could not set SCHED_FIFO %d (%s), refusing to start\n", RM_PRIO, strerror(rc)); return -1; }
    printf("rocket_rm: SCHED_FIFO priority %d\n", RM_PRIO);
    return 0;
}

/* After the path names are attached the process needs no privileged operation at all: it only receives messages and replies.
 * Deny every ability that is not listed (PROCMGR_AID_EOL) and lock the setting so it cannot be re-enabled. */
static int rm_drop_privileges(void) {
#if defined(PROCMGR_ADN_ROOT) && defined(PROCMGR_AID_EOL) && defined(PROCMGR_AOP_LOCK)
    int rc = procmgr_ability(0, PROCMGR_ADN_ROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_EOL);
    if (rc != EOK) { printf("rocket_rm: ERROR procmgr_ability failed (%s), refusing to serve with full privileges\n", strerror(rc)); return -1; }
    printf("rocket_rm: privileges dropped (procmgr_ability, all abilities denied and locked)\n");
    return 0;
#else
#error "this SDK has no procmgr_ability / PROCMGR_AOP_LOCK: the resource manager is built to drop privileges and will not compile without it"
#endif
}

/* ---- /dev/rocket/imu ---- */
static int imu_read(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb) {
    static imu_packet_t pkt;
    int status = iofunc_read_verify(ctp, msg, ocb, NULL);
    if (status != EOK) return status;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) return ENOSYS;
    if (msg->i.nbytes < sizeof pkt) return EMSGSIZE;           /* one whole packet per read */
    plant_advance();
    meas_t truth, m;
    booster_measure(&plant, &truth);
    memset(&pkt, 0, sizeof pkt);
    pkt.valid = sensor_read(&sensor, &truth, 0.01, &m);
    if (pkt.valid) { pkt.z = m.z; pkt.vz = m.vz; pkt.x = m.x; pkt.vx = m.vx; pkt.theta = m.theta; pkt.omega = m.omega; }
    else st.dropouts++;
    pkt.seq = ++imu_seq; pkt.ts_ns = now_ns();
    pkt.crc = imu_crc(&pkt);
    st.imu_reads++;
    _IO_SET_READ_NBYTES(ctp, sizeof pkt);
    SETIOV(ctp->iov, &pkt, sizeof pkt);
    return _RESMGR_NPARTS(1);
}

/* ---- /dev/rocket/gimbal ---- */
static int gimbal_write(resmgr_context_t *ctp, io_write_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_write_verify(ctp, msg, ocb, NULL);
    if (status != EOK) return status;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) return ENOSYS;
    size_t nbytes = msg->i.nbytes;
    char buf[128];
    if (nbytes == 0 || nbytes >= sizeof buf) return EMSGSIZE;
    if (resmgr_msgread(ctp, buf, nbytes, sizeof(msg->i)) == -1) return errno;
    plant_advance();
    if (nbytes == sizeof(gimbal_packet_t)) {                    /* binary, integrity-checked */
        gimbal_packet_t p; memcpy(&p, buf, sizeof p);
        if (p.crc != gimbal_crc(&p)) { st.crc_rejects++; return EBADMSG; }
        if (p.seq <= last_gimbal_seq) { st.stale_rejects++; return EBADMSG; }
        int64_t tnow = now_ns();                                /* compare against bounds; never subtract an untrusted int64 (INT64_MIN would overflow) */
        if (p.ts_ns < tnow - CMD_MAX_AGE_NS || p.ts_ns > tnow + CMD_MAX_AHEAD_NS) { st.stale_rejects++; return EBADMSG; }   /* stale or future timestamp */
        if (!cmd_values_ok(p.throttle, p.gimbal)) { st.range_rejects++; return EINVAL; }              /* NaN, inf or out of range */
        last_gimbal_seq = p.seq;
        cmd.throttle = p.throttle; cmd.gimbal = p.gimbal;
    } else {                                                    /* text, for the shell: "0.6 0.02" */
        buf[nbytes] = 0;
        double th, gi;
        if (parse_text_cmd(buf, &th, &gi) != 0) return EINVAL;
        if (!cmd_values_ok(th, gi)) { st.range_rejects++; return EINVAL; }
        cmd.throttle = th; cmd.gimbal = gi;
    }
    st.gimbal_writes++;
    _IO_SET_WRITE_NBYTES(ctp, nbytes);
    return _RESMGR_NPARTS(0);
}

/* ---- devctl, available on both nodes ---- */
static int rocket_devctl(resmgr_context_t *ctp, io_devctl_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_devctl_default(ctp, msg, ocb);
    if (status != _RESMGR_DEFAULT) return status;
    void *data = _DEVCTL_DATA(msg->i);
    switch (msg->i.dcmd) {
    case DCMD_ROCKET_GET_STATE:
        plant_advance();
        fill_state((rocket_state_t *)data);
        memset(&msg->o, 0, sizeof msg->o);
        msg->o.nbytes = sizeof(rocket_state_t);
        return _RESMGR_PTR(ctp, &msg->o, sizeof(msg->o) + sizeof(rocket_state_t));
    case DCMD_ROCKET_RESET: {
        rocket_reset_t r; memcpy(&r, data, sizeof r);
        if (!reset_ok(&r)) return EINVAL;
        plant_reset(r.x0, r.z0, r.vz0);
        memset(&msg->o, 0, sizeof msg->o);
        return _RESMGR_PTR(ctp, &msg->o, sizeof(msg->o));
    }
    default:
        return ENOSYS;
    }
}

/* By default a resource manager thread that receives a message adopts the SENDER's priority, so setting SCHED_FIFO 40 on the process
 * alone has no effect (pidin showed priority 10, the shell's). A channel created with _NTO_CHF_FIXED_PRIORITY keeps the receiver's own
 * priority, the same flag src/ipc.h uses for the plant's channel. The flags below are the ones the resmgr library needs on a channel. */
static dispatch_t *rm_dispatch_create(void) {
    unsigned fl = _NTO_CHF_FIXED_PRIORITY | _NTO_CHF_UNBLOCK | _NTO_CHF_COID_DISCONNECT;
#ifdef _NTO_CHF_DISCONNECT
    fl |= _NTO_CHF_DISCONNECT;
#endif
    int chid = ChannelCreate(fl);
    dispatch_t *d = chid >= 0 ? dispatch_create_channel(chid, DISPATCH_FLAG_NOLOCK) : NULL;
    if (!d) { printf("rocket_rm: ERROR fixed-priority channel failed (%s), refusing to start\n", strerror(errno)); return NULL; }
    printf("rocket_rm: fixed-priority channel\n");
    return d;
}

int main(void) {
    if (rm_set_priority() != 0) return 1;
    dispatch_t *dpp = rm_dispatch_create();
    if (!dpp) return 1;
    resmgr_attr_t attr;
    memset(&attr, 0, sizeof attr);
    attr.nparts_max = 1;
    attr.msg_max_size = 2048;

    static resmgr_connect_funcs_t connect_funcs;
    static resmgr_io_funcs_t imu_funcs, gimbal_funcs;
    static iofunc_attr_t imu_attr, gimbal_attr;
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs, _RESMGR_IO_NFUNCS, &imu_funcs);
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs, _RESMGR_IO_NFUNCS, &gimbal_funcs);
    imu_funcs.read = imu_read;       imu_funcs.devctl = rocket_devctl;
    gimbal_funcs.write = gimbal_write; gimbal_funcs.devctl = rocket_devctl;
    iofunc_attr_init(&imu_attr, S_IFCHR | 0444, NULL, NULL);       /* read-only node */
    iofunc_attr_init(&gimbal_attr, S_IFCHR | 0222, NULL, NULL);    /* write-only node */

    if (resmgr_attach(dpp, &attr, ROCKET_IMU_PATH, _FTYPE_ANY, 0, &connect_funcs, &imu_funcs, &imu_attr) == -1 ||
        resmgr_attach(dpp, &attr, ROCKET_GIMBAL_PATH, _FTYPE_ANY, 0, &connect_funcs, &gimbal_funcs, &gimbal_attr) == -1) {
        perror("resmgr_attach");
        return 1;
    }
    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    if (!ctp) { perror("dispatch_context_alloc"); return 1; }
    printf("rocket_rm: serving %s and %s\n", ROCKET_IMU_PATH, ROCKET_GIMBAL_PATH);
    if (rm_drop_privileges() != 0) return 1;
    fflush(stdout);
    for (;;) {
        ctp = dispatch_block(ctp);
        if (!ctp) { perror("dispatch_block"); return 1; }
        dispatch_handler(ctp);
    }
}
