/* touchdown.c - Touchdown: simulated vertical-landing flight computer on QNX, control path on native message passing.
 *
 * Roles (each its own process, forked by the launcher):
 *   sim      plant AND message server: owns the booster state, a channel and a 1 kHz timer pulse.
 *            It is the only writer of the vehicle state and of the command slots, so nothing
 *            in the control path is shared memory.
 *   primary  flight controller, 100 Hz: MsgSend(GET) for measurements, MsgSend(SET) with its command.
 *   backup   independent hot-standby controller, 100 Hz, same protocol (command slot 1).
 *   monitor  safety monitor: polls the sim over messages (heartbeat age and command sanity of whichever controller is in
 *            command, vehicle envelope) and asks it to switch to the backup, then kills the faulty primary; if the backup in
 *            command fails too it kills it for the supervisor to restart, or asks the plant for its safe action.
 *   chaos    fault injector (kill / segv / hang / leak / hog / bug)
 * The launcher (parent) is also the supervisor in "qnx" mode: it restarts any controller or monitor
 * that dies. "naive" mode = same code, no real-time priorities, no monitor, no restart.
 * Shared memory is now only for telemetry (written by the sim, read after the run), the event log,
 * and a few single-writer flags.
 *
 * The plant is chosen at compile time (plant.h): the booster, or with -DPLANT_INSTRUMENT a single-axis instrument
 * insertion model (build it via src/touchdown_inst.c). The architecture below does not change between plants; each
 * plant supplies its physics, sensors, two controllers, safety envelope and its own definition of the safe response.
 *
 * Usage: touchdown qnx|naive [none|kill|segv|hang|leak|hog|bug|corrupt|double|dhang|dnan|dbug] [inject_at_sim_seconds]
 *        touchdown serve [port] [dashboard.html]   (web server: GET / , /run?mode=..&fault=..&at=.. , /last)
 *        touchdown bench qnx|naive FAULT N          (N missions with randomised start and fault time; recovery-latency summary)
 * Educational simulation only. Not flight software. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <stdint.h>
#include <fcntl.h>
#include <errno.h>
#include <signal.h>
#include <time.h>
#include <unistd.h>
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include "plant.h"      /* the plant (booster by default, -DPLANT_INSTRUMENT for the instrument); see plant.h */
#include "ipc.h"
#include "pkt.h"

enum { R_SIM, R_PRIMARY, R_BACKUP, R_MONITOR, R_CHAOS, R_COUNT };
static const char *role_name[R_COUNT] = { "sim", "primary", "backup", "monitor", "chaos" };
/* Architecture modes, cumulative layers used for the ablation study. "qnx" is the full architecture.
 * Estimator and integrity checks are ON in every mode except the two "minus" modes at the end. */
enum { M_NAIVE, M_RT, M_RT_SUP, M_RT_BACKUP, M_FULL, M_FULL_NOEST, M_FULL_NOCRC, M_NMODES };
static const char *mode_name[M_NMODES] = { "naive", "rt", "rt_sup", "rt_backup", "qnx", "qnx_noest", "qnx_nocrc" };
static const char *mode_desc[M_NMODES] = {
    "NAIVE (no priorities, no monitor, no restart)",
    "RT scheduling only",
    "RT scheduling + supervisor restart",
    "RT scheduling + independent backup + monitor (no restart)",
    "QNX (RT priorities, backup, monitor, supervisor)",
    "QNX without the estimator (raw noisy sensors)",
    "QNX without CRC / sequence checks" };
static int mode_from_name(const char *n) { for (int i = 0; i < M_NMODES; i++) if (!strcmp(n, mode_name[i])) return i; return -1; }
/* double = primary hangs, then the controller in command is killed 3 s later. The three d* faults are compound faults too: the primary
 * hangs, then 3 s later the BACKUP in command hangs (dhang), sends a non-finite command (dnan) or sends a harmful but finite command (dbug). */
enum { F_NONE, F_KILL, F_SEGV, F_HANG, F_LEAK, F_HOG, F_BUG, F_CORRUPT, F_DOUBLE, F_DHANG, F_DNAN, F_DBUG, F_LAST = F_DBUG,
       F_NANCMD = 100 /* internal: a controller starts sending non-finite commands */ };
static const char *fault_name[] = { "none", "kill", "segv", "hang", "leak", "hog", "bug", "corrupt", "double", "dhang", "dnan", "dbug" };

#define NEVENTS 32
typedef struct { double t; char msg[128]; } event_t;

#define MAXSAMP 4096

typedef struct {
    plant_t plant;                     /* written by sim only */
    volatile int landed;               /* 0 flying, 1 landed, 2 crashed */
    volatile uint64_t ticks;           /* sim ticks so far (atomic: written by the sim, read by the supervisor) */
    volatile uint64_t sim_t_us;        /* simulated time in microseconds (atomic): the clock that schedules faults and stamps events */
    volatile double sim_max_jit_us;    /* worst |interval - 1 ms| of the sim loop */
    volatile uint64_t sim_misses;      /* intervals off by more than 500 us */
    volatile int nsamp;                /* samples recorded (every 50 sim ms) */
    sample_t samp[MAXSAMP];
    int fault; double at;

    volatile int active;               /* which command slot the sim obeys (telemetry copy; sim is the only writer) */
    volatile int safe;                 /* 0, or the plant's safe action in force (PSA_HOLD / PSA_RETRACT); telemetry copy */
    volatile int sim_pid, sim_chid;    /* where clients find the sim's channel (published once, by the sim) */

    volatile uint64_t crc_rejects;     /* command packets the sim discarded (bad CRC or stale sequence) */
    volatile uint64_t sensor_dropouts; /* sensor packets the sim dropped on purpose (noise model) */
    volatile unsigned rx_bad[3];       /* replies a client rejected (bad CRC / stale seq / dropout), per client */
    volatile double wcet_us[2];        /* worst-case time of one estimator + control computation, per controller */
    volatile double loop_us[2];        /* worst-case sensor-read to command-acknowledged time, per controller */
    volatile double sim_tick_us;       /* worst-case time the sim spends on one 1 kHz tick */
    volatile int backup_age_ms;        /* age of the backup's command at the moment of the switch */

    volatile int inject;               /* fault code for the primary to act on */
    volatile int inject2;              /* fault code for the backup to act on (compound-fault tests) */
    int mode, f_rt, f_sup, f_mon, f_est, f_crc;   /* architecture mode and the feature flags derived from it */
    pid_t pid[R_COUNT];
    volatile int restarts;
    volatile unsigned ev_n;
    event_t ev[NEVENTS];
} shared_t;

static shared_t *S;

/* Cross-process flags, handshakes and counters are accessed with explicit C11-style atomic builtins (sequentially consistent), so the
 * compiler and CPU may not reorder or tear them. Everything else in shared_t (telemetry doubles, worst-case maxima, the plant copy,
 * the event text) is still plain `volatile` data with a single writer; see README "Limits". */
#define SH_LD(x)     __atomic_load_n(&(x), __ATOMIC_SEQ_CST)
#define SH_ST(x, v)  __atomic_store_n(&(x), (v), __ATOMIC_SEQ_CST)
#define SH_ADD(x, v) __atomic_fetch_add(&(x), (v), __ATOMIC_SEQ_CST)
static double sim_time(void) { return (double)SH_LD(S->sim_t_us) * 1e-6; }   /* simulated seconds, read atomically */

static int64_t now_ns(void) {
    struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}
static void sleep_until(int64_t t) {
    struct timespec ts = { (time_t)(t / 1000000000LL), (long)(t % 1000000000LL) };
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
}
static void event(const char *fmt, ...) {
    unsigned i = __sync_fetch_and_add(&S->ev_n, 1) % NEVENTS;
    S->ev[i].t = sim_time();
    va_list ap; va_start(ap, fmt);
    vsnprintf(S->ev[i].msg, sizeof S->ev[i].msg, fmt, ap);
    va_end(ap);
}

/* Real-time scheduling is applied only in modes with RT scheduling, and only on QNX. */
static void set_sched(int policy, int prio) {
#ifdef __QNX__
    struct sched_param sp; sp.sched_priority = prio;
    pthread_setschedparam(pthread_self(), policy, &sp);
#else
    (void)policy; (void)prio;
#endif
}
static void rt_prio(int prio) {
    if (!S->f_rt) return;
    set_sched(SCHED_FIFO, prio);
#ifdef __QNX__
    mlockall(MCL_CURRENT | MCL_FUTURE);
#endif
}

static void record_sample(const plant_t *p, int act) {
    if (S->nsamp >= MAXSAMP) return;
    sample_t *q = &S->samp[S->nsamp];
    q->t = p->t; plant_sample(p, q->c); q->act = act;
    S->nsamp++;
}

/* ---- protocol between sim (server) and clients ---- */
enum { M_GET = 1, M_SET, M_MON };
enum { A_NONE = 0, A_SWITCH, A_HOLD, A_RETRACT };   /* monitor -> sim: take the backup, or apply the plant's safe action */
/* Every message carries: a monotonic sequence number, a monotonic timestamp and a CRC-32 over the whole struct (crc field = 0 while computing). */
typedef struct { uint64_t seq; int64_t ts; uint32_t crc; int type, idx, action, src; cmd_t cmd; } req_t;
typedef struct { uint64_t seq; int64_t ts; uint32_t crc; meas_t m; int active, safe, age0_ms, cmd0_ok, age1_ms, cmd1_ok, landed, valid; } rep_t;
static uint32_t req_crc(const req_t *r) { req_t t = *r; t.crc = 0; return crc32_buf(&t, sizeof t); }
static uint32_t rep_crc(const rep_t *r) { rep_t t = *r; t.crc = 0; return crc32_buf(&t, sizeof t); }
static int g_corrupt_tx;            /* fault model: this process's outgoing command packets get a bit flipped after sealing */

static void role_sim(void) {
    rt_prio(60);
    plant_t b = S->plant;                         /* state is private to this process */
    cmd_t cmd[2]; memset(cmd, 0, sizeof cmd);
    int active = 0, safe = 0;                     /* safe: 0, or the safe action (hold / retract) that overrides both controllers */
    long age[2] = { 0, 0 };                       /* ms (sim time) since each controller last sent a command */
    int chid = ipc_server_open(S->f_rt ? 60 : -1);
    if (chid < 0) { perror("ipc_server_open"); return; }
    SH_ST(S->sim_pid, getpid());
    SH_ST(S->sim_chid, chid);
    union { req_t r; char pad[256]; } in;
    int64_t prev = 0;
    uint64_t last_seq[4] = { 0, 0, 0, 0 };
    sensor_t sensor; sensor_init(&sensor, 20241130u);
    meas_t last_good; plant_measure(&b, &last_good);
    record_sample(&b, 0);
    while (!b.landed && b.t < PLANT_T_MAX) {
        int token = 0;
        int kind = ipc_server_wait(&in, sizeof in, &token);
        if (kind < 0) break;
        if (kind == IPC_TICK) {
            int64_t n = ipc_now_ns();
            int64_t tk0 = n;
            if (prev && SH_LD(S->ticks) > 200) {
                double j = fabs((n - prev) / 1000.0 - 1000.0);
                if (j > S->sim_max_jit_us) S->sim_max_jit_us = j;
                if (j > 500.0) S->sim_misses++;
            }
            prev = n;
            cmd_t sc; const cmd_t *cu = &cmd[active];
            if (safe) { plant_safe_cmd(&b, safe, &sc); cu = &sc; }   /* the plant's own safe response overrides the controllers */
            plant_step(&b, cu, 0.001);
            age[0]++; age[1]++;
            S->plant = b; SH_ST(S->active, active); SH_ST(S->safe, safe);     /* telemetry copy */
            SH_ST(S->sim_t_us, (uint64_t)(b.t * 1e6 + 0.5));
            uint64_t tk = SH_ADD(S->ticks, 1) + 1;
            if (tk % 50 == 0) record_sample(&b, safe ? 2 : active);
            { double us = (ipc_now_ns() - tk0) / 1000.0; if (tk > 200 && us > S->sim_tick_us) S->sim_tick_us = us; }
            continue;
        }
        rep_t rep; memset(&rep, 0, sizeof rep);
        rep.seq = in.r.seq;
        int src = in.r.src >= 0 && in.r.src < 4 ? in.r.src : 3;
        int good = !S->f_crc || (in.r.crc == req_crc(&in.r) && in.r.seq > last_seq[src]);   /* integrity + freshness check */
        if (good) last_seq[src] = in.r.seq;
        else { if (SH_ADD(S->crc_rejects, 1) == 0) event("SIM: bad CRC / stale sequence on %s packet, dropped", in.r.src == 0 ? "primary" : in.r.src == 1 ? "backup" : "monitor"); }
        if (good && in.r.type == M_SET && in.r.idx >= 0 && in.r.idx < 2) { cmd[in.r.idx] = in.r.cmd; age[in.r.idx] = 0; }
        if (good && in.r.type == M_MON && in.r.action == A_SWITCH && !active) { active = 1; S->backup_age_ms = (int)age[1]; }
        if (good && in.r.type == M_MON && (in.r.action == A_HOLD || in.r.action == A_RETRACT) && !safe)
            safe = in.r.action == A_HOLD ? PSA_HOLD : PSA_RETRACT;
        plant_t tb = b; meas_t truth; plant_measure(&tb, &truth);
        rep.valid = sensor_read(&sensor, &truth, 0.01, &rep.m);   /* noisy, may drop out */
        if (!rep.valid) { rep.m = last_good; SH_ADD(S->sensor_dropouts, 1); } else last_good = rep.m;
        rep.active = active; rep.safe = safe; rep.landed = b.landed;
        rep.age0_ms = (int)age[0];
        rep.cmd0_ok = plant_cmd_finite(&cmd[0]);
        rep.age1_ms = (int)age[1];                     /* the backup's own heartbeat and command validity, so the monitor can supervise whichever controller is in command */
        rep.cmd1_ok = plant_cmd_finite(&cmd[1]);
        rep.ts = ipc_now_ns();
        rep.crc = rep_crc(&rep);
        ipc_server_reply(token, &rep, sizeof rep);
    }
    S->plant = b; SH_ST(S->active, active); SH_ST(S->safe, safe);
    SH_ST(S->sim_t_us, (uint64_t)(b.t * 1e6 + 0.5));
    record_sample(&b, safe ? 2 : active);
    SH_ST(S->landed, b.landed);
}

static int client_call(int slot, uint64_t *seq, int type, int idx, int action, const cmd_t *c, rep_t *rep) {
    req_t rq; memset(&rq, 0, sizeof rq);
    rq.seq = ++*seq; rq.ts = ipc_now_ns(); rq.type = type; rq.idx = idx; rq.action = action; rq.src = slot;
    if (c) rq.cmd = *c;
    rq.crc = req_crc(&rq);
    if (g_corrupt_tx && type == M_SET) ((unsigned char *)&rq.cmd)[7] ^= 0x40;   /* bit flip in transit, after the CRC was sealed (top exponent bit: throttle becomes huge, then clamps to full) */
    int r = ipc_client_call(&rq, sizeof rq, rep, sizeof *rep);
    if (r >= 0 && S->f_crc && (rep->crc != rep_crc(rep) || rep->seq != rq.seq)) { rep->valid = 0; SH_ADD(S->rx_bad[slot < 3 ? slot : 2], 1); }   /* corrupt or stale reply */
    else if (r >= 0 && !rep->valid) SH_ADD(S->rx_bad[slot < 3 ? slot : 2], 1);
    return r;
}

/* State used by the controllers: the estimator's output, or (ablation) the last raw sensor packet. */
static int get_state(est_t *e, const rep_t *rep, int *raw_have, meas_t *out) {
    if (S->f_est) return est_update(e, rep->valid ? &rep->m : NULL, 0.01, out);
    if (rep->valid) { *out = rep->m; *raw_have = 1; }
    return *raw_have;
}

static int client_connect(int slot) {
    for (int i = 0; i < 2000 && !SH_LD(S->sim_chid); i++) usleep(1000);   /* wait for the sim to publish its channel */
    if (!SH_LD(S->sim_chid)) return -1;
    return ipc_client_open(slot, SH_LD(S->sim_pid), SH_LD(S->sim_chid));
}

static void role_ctrl(int idx) {
    rt_prio(idx == 0 ? 52 : 53);   /* backup above primary so a runaway primary cannot starve it */
    ctrl_backup_reset();
    struct rlimit nocore = { 0, 0 };
    setrlimit(RLIMIT_CORE, &nocore);   /* deliberate crashes must not fill the disk with core dumps */
    if (client_connect(idx) < 0) return;
    uint64_t seq = (uint64_t)(ipc_now_ns() / 1000);   /* sequence starts from the clock so a restarted process is still monotonic */
    uint64_t seq0 = seq;
    int64_t next = ipc_now_ns();
    int leaking = 0, bugged = 0, nan_out = 0; size_t leaked = 0;
    est_t est; memset(&est, 0, sizeof est);       /* each controller runs its own estimator */
    meas_t em; memset(&em, 0, sizeof em);
    int raw_have = 0;
    for (;;) {
        next += 10000000;
        sleep_until(next);
        {
            volatile int *slot = idx == 0 ? &S->inject : &S->inject2;   /* the primary and the backup each have their own fault slot */
            int f = __atomic_exchange_n(slot, 0, __ATOMIC_SEQ_CST);     /* take the fault and clear the slot in one atomic step */
            if (f == F_SEGV) { *(volatile int *)0 = 1; }
            if (f == F_HANG) { for (;;) { } }
            if (f == F_LEAK) leaking = 1;
            if (f == F_BUG) bugged = 1;      /* silent logic bug: keeps running and heartbeating, the plant defines the harmful command */
            if (f == F_NANCMD) nan_out = 1;  /* the controller starts sending non-finite commands */
            if (f == F_CORRUPT) g_corrupt_tx = 1;   /* bus fault: outgoing commands are corrupted in transit */
        }
        if (leaking) {                       /* grows 1 MB per cycle; own budget check */
            char *p = malloc(1 << 20);
            if (p) { memset(p, 1, 1 << 20); leaked += 1 << 20; }
            if (!p || leaked > (64u << 20)) abort();   /* memory budget exceeded */
        }
        rep_t rep;
        int64_t t_loop = ipc_now_ns();
        if (client_call(idx, &seq, M_GET, idx, A_NONE, NULL, &rep) < 0 || rep.landed) break;
        int64_t t_c0 = ipc_now_ns();
        cmd_t c;
        /* estimator: fuse the noisy packet, or coast if it was lost / failed its checks */
        if (!get_state(&est, &rep, &raw_have, &em)) continue;
        if (idx == 0) ctrl_primary(&em, &c); else ctrl_backup_step(&em, &c);   /* two independent designs */
        if (bugged) plant_cmd_bug(&c);   /* the plant defines what a plausible silent bug looks like */
        if (nan_out) plant_cmd_nan(&c);
        double wcet = (ipc_now_ns() - t_c0) / 1000.0;
        if (client_call(idx, &seq, M_SET, idx, A_NONE, &c, &rep) < 0) break;
        double lp = (ipc_now_ns() - t_loop) / 1000.0;
        if (seq - seq0 > 40) {                      /* ignore start-up */
            if (wcet > S->wcet_us[idx]) S->wcet_us[idx] = wcet;
            if (lp > S->loop_us[idx]) S->loop_us[idx] = lp;
        }
    }
}

static void role_monitor(void) {
    rt_prio(56);
    if (client_connect(2) < 0) return;
    uint64_t seq = (uint64_t)(ipc_now_ns() / 1000);
    est_t est; memset(&est, 0, sizeof est);
    meas_t em; memset(&em, 0, sizeof em);
    int raw_have = 0;
    int64_t next = ipc_now_ns();
    int64_t hold_off_until = 0;      /* after the backup process is replaced (by the supervisor, or by this monitor), give the new one time to start sending before judging it */
    pid_t seen_backup_pid = SH_LD(S->pid[R_BACKUP]);
    int stuck_logged = 0;
    for (;;) {
        next += 10000000;
        sleep_until(next);
        rep_t rep;
        if (client_call(2, &seq, M_MON, 0, A_NONE, NULL, &rep) < 0 || rep.landed) break;
        if (!get_state(&est, &rep, &raw_have, &em)) continue;   /* envelope judged on filtered data */
        if (rep.safe) continue;                                 /* a safe action is already in force */
        if (SH_LD(S->pid[R_BACKUP]) != seen_backup_pid) {              /* the supervisor replaced the backup: its first command is still on the way */
            seen_backup_pid = SH_LD(S->pid[R_BACKUP]);
            hold_off_until = ipc_now_ns() + 150000000LL;
        }
        /* Supervise whichever controller is in command: its heartbeat age and command validity. The state envelope is judged
         * from vehicle state only (never by comparing the two controllers), and after takeover only where the plant keeps it armed. */
        int bk = rep.active != 0;
        int age = bk ? rep.age1_ms : rep.age0_ms;
        int cmd_ok = bk ? rep.cmd1_ok : rep.cmd0_ok;
        int env = (!bk || PLANT_MONITOR_ALWAYS) ? plant_envelope(&em) : 0;
        char whybuf[64];
        const char *why = NULL; int reason = 0;
        if (age > 50) { snprintf(whybuf, sizeof whybuf, "%s heartbeat lost (>50 ms)", bk ? "backup" : "primary"); why = whybuf; reason = REASON_HEARTBEAT; }
        else if (!cmd_ok) { snprintf(whybuf, sizeof whybuf, "%s command not finite", bk ? "backup" : "primary"); why = whybuf; reason = REASON_NONFINITE; }
        else if (env) { why = plant_env_text(env); reason = env; }
        if (!why) continue;
        if (bk && (reason == REASON_HEARTBEAT || reason == REASON_NONFINITE)) {
            /* The backup, already in command, is itself failing. There is no further controller to hand over to. */
            if (ipc_now_ns() < hold_off_until) continue;
            if (S->f_sup) {                                     /* a supervisor exists: replace the backup with a fresh one */
                hold_off_until = ipc_now_ns() + 300000000LL;
                event("MONITOR: %s -> killing the backup, the supervisor restarts it", why);
                kill(SH_LD(S->pid[R_BACKUP]), SIGKILL);
                continue;
            }
            int act = plant_backup_failed_action(reason, &em);  /* no supervisor: the plant decides whether a safe state exists */
            if (act == PSA_BACKUP) {
                if (!stuck_logged) { stuck_logged = 1; event("MONITOR: %s -> no controller left and no safe state", why); }
                continue;
            }
            client_call(2, &seq, M_MON, 0, act == PSA_HOLD ? A_HOLD : A_RETRACT, NULL, &rep);
            event("MONITOR: %s -> safe action %s", why, act == PSA_HOLD ? "HOLD" : "RETRACT");
            continue;
        }
        int act = plant_safe_action(reason, &em);               /* the plant decides WHAT the safe response is */
        if (act == PSA_BACKUP) {
            if (rep.active) continue;                           /* backup already in command */
            client_call(2, &seq, M_MON, 0, A_SWITCH, NULL, &rep);
            event("MONITOR: %s -> switched to backup, killing primary", why);
            kill(SH_LD(S->pid[R_PRIMARY]), SIGKILL);   /* a runaway RT task must be stopped, not just ignored */
        } else {
            client_call(2, &seq, M_MON, 0, act == PSA_HOLD ? A_HOLD : A_RETRACT, NULL, &rep);
            event("MONITOR: %s -> safe action %s", why, act == PSA_HOLD ? "HOLD" : "RETRACT");
        }
    }
}

static void role_chaos(int fault, double at) {
    if (S->f_rt) set_sched(SCHED_RR, 10);   /* faults run at ordinary priority */
    while (!SH_LD(S->landed) && sim_time() < at) usleep(10000);
    if (SH_LD(S->landed)) return;
    event("CHAOS: inject %s", fault_name[fault]);
    if (fault == F_KILL) kill(SH_LD(S->pid[R_PRIMARY]), SIGKILL);
    else if (fault == F_DOUBLE) {           /* primary hangs now (monitor fails over); 3 s later the controller then in command is killed */
        SH_ST(S->inject, F_HANG);
        while (!SH_LD(S->landed) && sim_time() < at + 3.0) usleep(10000);
        if (SH_LD(S->landed)) return;
        int victim = SH_LD(S->active) ? R_BACKUP : R_PRIMARY;
        event("CHAOS: second fault, %s killed", role_name[victim]);
        if (SH_LD(S->pid[victim]) > 0) kill(SH_LD(S->pid[victim]), SIGKILL);
    }
    else if (fault == F_DHANG || fault == F_DNAN || fault == F_DBUG) {   /* the recovery mechanism itself fails: the backup in command goes bad 3 s later */
        SH_ST(S->inject, F_HANG);
        while (!SH_LD(S->landed) && sim_time() < at + 3.0) usleep(10000);
        if (SH_LD(S->landed)) return;
        int f2 = fault == F_DHANG ? F_HANG : fault == F_DNAN ? F_NANCMD : F_BUG;
        const char *what = fault == F_DHANG ? "hangs" : fault == F_DNAN ? "sends non-finite commands" : "starts sending harmful commands";
        event("CHAOS: second fault, %s %s", SH_LD(S->active) ? "backup" : "primary", what);
        if (SH_LD(S->active)) SH_ST(S->inject2, f2); else SH_ST(S->inject, f2);
    }
    else if (fault == F_HOG) {
        for (int i = 0; i < 4; i++) if (fork() == 0) { for (;;) { } }
    } else SH_ST(S->inject, fault);
}

static pid_t spawn_role(int role, int fault, double at) {
    pid_t p = fork();
    if (p == 0) {
        switch (role) {
        case R_SIM: role_sim(); break;
        case R_PRIMARY: role_ctrl(0); break;
        case R_BACKUP: role_ctrl(1); break;
        case R_MONITOR: role_monitor(); break;
        case R_CHAOS: role_chaos(fault, at); break;
        }
        _exit(0);
    }
    SH_ST(S->pid[role], p);
    return p;
}

static int quiet;                                   /* bench mode: no per-mission console output */
static double g_scn[3] = PLANT_SCN_DEFAULT;        /* scenario: start conditions, meaning defined by the plant */

static void run_mission(int mode, int fault, double at) {
    memset(S, 0, sizeof *S);
    S->mode = mode; S->fault = fault; S->at = at;
    S->f_rt = mode >= M_RT;
    S->f_sup = mode == M_RT_SUP || mode >= M_FULL;
    S->f_mon = mode >= M_RT_BACKUP;
    S->f_est = mode != M_FULL_NOEST;
    S->f_crc = mode != M_FULL_NOCRC;
    int qnx = S->f_sup;                 /* supervisor restarts dead roles */
    plant_init(&S->plant, g_scn);
    ipc_parent_init();

    setpgid(0, 0);                      /* own process group, so cleanup cannot hit the server */
    if (S->f_rt) set_sched(SCHED_FIFO, 57); /* supervisor outranks everything it supervises except sim and monitor */
    if (!quiet) printf("touchdown: mode=%s fault=%s at=%.1fs\n", mode_desc[mode], fault_name[fault], at);

    spawn_role(R_SIM, 0, 0);
    spawn_role(R_PRIMARY, 0, 0);
    if (S->f_mon) { spawn_role(R_BACKUP, 0, 0); spawn_role(R_MONITOR, 0, 0); }
    if (fault != F_NONE) spawn_role(R_CHAOS, fault, at);

    int64_t t0 = now_ns();
    uint64_t printed = 0;
    while (!SH_LD(S->landed) && now_ns() - t0 < 60000000000LL) {
        usleep(10000);
        int st; pid_t p;
        while ((p = waitpid(-1, &st, WNOHANG)) > 0) {
            int r;
            for (r = 0; r < R_COUNT; r++) if (SH_LD(S->pid[r]) == p) break;
            if (r == R_COUNT || r == R_CHAOS || r == R_SIM || SH_LD(S->landed)) continue;
            char how[32];
            if (WIFSIGNALED(st)) snprintf(how, sizeof how, "signal %d", WTERMSIG(st));
            else snprintf(how, sizeof how, "exit %d", WEXITSTATUS(st));
            if (qnx) {
                SH_ST(S->inject, 0); SH_ST(S->inject2, 0);
                spawn_role(r, 0, 0);
                SH_ADD(S->restarts, 1);
                event("SUPERVISOR: %s died (%s), restarted", role_name[r], how);
            } else {
                event("%s died (%s), nothing restarts it", role_name[r], how);
            }
        }
        if (!quiet && SH_LD(S->ticks) / 500 > printed) {
            printed = SH_LD(S->ticks) / 500;
            char st[160]; plant_status(&S->plant, st, sizeof st);
            printf("t=%6.1f %s ctl=%s\n", S->plant.t, st,
                   SH_LD(S->safe) ? "SAFE" : SH_LD(S->active) ? "BACKUP" : "primary");
        }
    }
    usleep(100000);
    int outcome = SH_LD(S->landed);
    char rtxt[128]; plant_result_text(&S->plant, rtxt, sizeof rtxt);
    if (!quiet) printf("RESULT %s mode=%s fault=%s t=%.2f %s ctl=%s restarts=%d sim_max_jitter_us=%.1f sim_misses=%llu wcet_us=%.1f/%.1f loop_us=%.1f/%.1f sim_tick_us=%.1f crc_rejects=%llu dropouts=%llu backup_age_ms=%d\n",
           plant_outcome(outcome),
           mode_name[mode], fault_name[fault], S->plant.t, rtxt,
           SH_LD(S->safe) ? "safe" : SH_LD(S->active) ? "backup" : "primary", SH_LD(S->restarts), S->sim_max_jit_us,
           (unsigned long long)S->sim_misses, S->wcet_us[0], S->wcet_us[1], S->loop_us[0], S->loop_us[1], S->sim_tick_us,
           (unsigned long long)SH_LD(S->crc_rejects), (unsigned long long)SH_LD(S->sensor_dropouts), S->backup_age_ms);
    unsigned n = S->ev_n < NEVENTS ? S->ev_n : NEVENTS;
    if (!quiet) for (unsigned i = 0; i < n; i++) printf("  event t=%6.2f  %s\n", S->ev[i].t, S->ev[i].msg);
    fflush(stdout);
    signal(SIGTERM, SIG_IGN);
    kill(0, SIGTERM);                   /* stop children, including any hogs */
}

/* Runs one mission in a child process so the caller (server) is never in its group. */
static void run_mission_forked(int mode, int fault, double at) {
    fflush(stdout);                     /* do not let the child flush the parent's buffered output a second time */
    pid_t p = fork();
    if (p == 0) { run_mission(mode, fault, at); fflush(stdout); _exit(0); }
    int st; waitpid(p, &st, 0);
}


/* Time from the injected fault to the first recovery action (monitor failover or supervisor restart), in ms of sim time. */
static double recovery_ms(void) {
    unsigned n = S->ev_n < NEVENTS ? S->ev_n : NEVENTS;
    double tc = -1;
    for (unsigned i = 0; i < n; i++) {
        if (tc < 0) { if (!strncmp(S->ev[i].msg, "CHAOS", 5)) tc = S->ev[i].t; }
        else if (!strncmp(S->ev[i].msg, "MONITOR", 7) || !strncmp(S->ev[i].msg, "SUPERVISOR", 10))
            return (S->ev[i].t - tc) * 1000.0;
    }
    return -1;
}
/* Compound faults: time from the second injected fault (the "CHAOS: second fault" event) to the next recovery action, or -1. */
static int g_second_fault;
static double recovery2_ms(void) {
    unsigned n = S->ev_n < NEVENTS ? S->ev_n : NEVENTS;
    double tc = -1;
    g_second_fault = 0;
    for (unsigned i = 0; i < n; i++) {
        if (tc < 0) { if (!strncmp(S->ev[i].msg, "CHAOS: second fault", 19)) { tc = S->ev[i].t; g_second_fault = 1; } }
        else if (!strncmp(S->ev[i].msg, "MONITOR", 7) || !strncmp(S->ev[i].msg, "SUPERVISOR", 10))
            return (S->ev[i].t - tc) * 1000.0;
    }
    return -1;
}
static int cmp_d(const void *a, const void *b) { double x = *(const double *)a, y = *(const double *)b; return (x > y) - (x < y); }

static void bench(int mode, int fault, int trials, int csv_header) {
    quiet = 1;
    unsigned seed = 12345;                          /* same scenarios for every mode/fault: paired comparison */
    int landed = 0, crashed = 0, other = 0, nrec = 0;
    double rec[1024], worst_jit = 0, worst_wcet = 0, worst_loop = 0;
    if (trials > 1000) trials = 1000;
    if (csv_header) printf("CSV,mode,fault,noise_scale,dropout_p,trial,fault_at_s," PLANT_CSV_SCN ",outcome," PLANT_CSV_FINAL ",restarts,recovery_ms,max_jitter_us,jitter_misses,wcet_us,loop_us,crc_rejects,dropouts,second_fault,recovery2_ms\n");
    for (int i = 0; i < trials; i++) {
        double at;
        plant_bench_scenario(&seed, g_scn, &at);
        run_mission_forked(mode, fault, at);
        double r = recovery_ms();
        double r2 = recovery2_ms();
        if (SH_LD(S->landed) == 1) landed++; else if (SH_LD(S->landed) == 2) crashed++; else other++;
        if (r >= 0 && nrec < 1024) rec[nrec++] = r;
        if (S->sim_max_jit_us > worst_jit) worst_jit = S->sim_max_jit_us;
        double w = S->wcet_us[0] > S->wcet_us[1] ? S->wcet_us[0] : S->wcet_us[1];
        double lp = S->loop_us[0] > S->loop_us[1] ? S->loop_us[0] : S->loop_us[1];
        if (w > worst_wcet) worst_wcet = w;
        if (lp > worst_loop) worst_loop = lp;
        const char *res = plant_outcome(SH_LD(S->landed));
        printf("TRIAL %d mode=%s fault=%s at=%.2f start=(" PLANT_START_FMT ") %s " PLANT_CSV_FINAL "=%.2f restarts=%d recovery_ms=%.0f max_jitter_us=%.1f misses=%llu\n",
               i + 1, mode_name[mode], fault_name[fault], at, g_scn[0], g_scn[1], g_scn[2], res, plant_final(&S->plant),
               SH_LD(S->restarts), r, S->sim_max_jit_us, (unsigned long long)S->sim_misses);
        printf("CSV,%s,%s,%.2f,%.3f,%d,%.2f," PLANT_CSV_SCN_FMT ",%s,%.2f,%d,%.0f,%.1f,%llu,%.2f,%.2f,%llu,%llu,%d,%.0f\n",
               mode_name[mode], fault_name[fault], g_noise_scale, g_dropout_p, i + 1, at, g_scn[0], g_scn[1], g_scn[2], res,
               plant_final(&S->plant), SH_LD(S->restarts), r, S->sim_max_jit_us, (unsigned long long)S->sim_misses, w, lp,
               (unsigned long long)SH_LD(S->crc_rejects), (unsigned long long)SH_LD(S->sensor_dropouts), g_second_fault, r2);
        fflush(stdout);
    }
    printf("SUMMARY mode=%s fault=%s noise=%.1f dropout=%.2f trials=%d landed=%d crashed=%d other=%d", mode_name[mode],
           fault_name[fault], g_noise_scale, g_dropout_p, trials, landed, crashed, other);
    if (nrec) { qsort(rec, nrec, sizeof rec[0], cmp_d);
        printf(" recovery_ms(min/median/max)=%.0f/%.0f/%.0f", rec[0], rec[nrec / 2], rec[nrec - 1]); }
    printf(" worst_jitter_us=%.1f worst_wcet_us=%.1f worst_loop_us=%.1f\n", worst_jit, worst_wcet, worst_loop);
}

static void json_str(FILE *f, const char *s) {
    fputc('"', f);
    for (; *s; s++) { if (*s == '"' || *s == '\\') fputc('\\', f); fputc(*s, f); }
    fputc('"', f);
}

static void send_run_json(FILE *f) {
    const char *res = plant_outcome(SH_LD(S->landed));
    char rj[160]; plant_result_json(&S->plant, rj, sizeof rj);
    fprintf(f, "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\n"
               "Cache-Control: no-store\r\nConnection: close\r\n\r\n");
    fprintf(f, "{\"plant\":\"" PLANT_NAME "\",\"channels\":[" PLANT_CHANNELS "],"
               "\"mode\":\"%s\",\"fault\":\"%s\",\"at\":%.1f,\"result\":\"%s\",\"t\":%.2f,%s,"
               "\"restarts\":%d,\"ctl\":\"%s\",\"jit_max_us\":%.1f,\"jit_miss\":%llu,\"ticks\":%llu,"
               "\"wcet_us\":[%.1f,%.1f],\"loop_us\":[%.1f,%.1f],\"tick_us\":%.1f,\"crc_rejects\":%llu,\"dropouts\":%llu,\"backup_age_ms\":%d,\"samples\":[",
            mode_name[S->mode], fault_name[S->fault], S->at, res, S->plant.t, rj,
            SH_LD(S->restarts), SH_LD(S->safe) ? "safe" : SH_LD(S->active) ? "backup" : "primary", S->sim_max_jit_us,
            (unsigned long long)S->sim_misses, (unsigned long long)SH_LD(S->ticks), S->wcet_us[0], S->wcet_us[1], S->loop_us[0], S->loop_us[1],
            S->sim_tick_us, (unsigned long long)SH_LD(S->crc_rejects), (unsigned long long)SH_LD(S->sensor_dropouts), S->backup_age_ms);
    for (int i = 0; i < S->nsamp; i++) {
        sample_t *p = &S->samp[i];
        fprintf(f, i ? "," PLANT_SAMPLE_FMT : PLANT_SAMPLE_FMT,
                p->t, p->c[0], p->c[1], p->c[2], p->c[3], p->c[4], p->c[5], p->c[6], p->c[7], p->act);
    }
    fprintf(f, "],\"events\":[");
    unsigned n = S->ev_n < NEVENTS ? S->ev_n : NEVENTS;
    for (unsigned i = 0; i < n; i++) {
        fprintf(f, "%s[%.2f,", i ? "," : "", S->ev[i].t);
        json_str(f, S->ev[i].msg);
        fputc(']', f);
    }
    fprintf(f, "]}");
}

static void send_text(FILE *f, int code, const char *type, const char *body) {
    fprintf(f, "HTTP/1.1 %d X\r\nContent-Type: %s\r\nAccess-Control-Allow-Origin: *\r\nConnection: close\r\n\r\n%s",
            code, type, body);
}

static void serve(int port, const char *html_path) {
    signal(SIGPIPE, SIG_IGN);
    int ls = socket(AF_INET, SOCK_STREAM, 0);
    if (ls < 0) { perror("socket"); exit(1); }
    int one = 1; setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in a; memset(&a, 0, sizeof a);
    a.sin_family = AF_INET; a.sin_addr.s_addr = htonl(INADDR_ANY); a.sin_port = htons(port);
    if (bind(ls, (struct sockaddr *)&a, sizeof a) < 0 || listen(ls, 4) < 0) { perror("bind/listen"); exit(1); }
    printf("touchdown server on port %d, dashboard file %s\n", port, html_path);
    fflush(stdout);
    for (;;) {
        int c = accept(ls, NULL, NULL);
        if (c < 0) continue;
        char req[2048]; ssize_t n = read(c, req, sizeof req - 1);
        if (n <= 0) { close(c); continue; }
        req[n] = 0;
        char path[512] = "";
        sscanf(req, "GET %511s", path);
        FILE *f = fdopen(c, "w");
        if (!f) { close(c); continue; }
        if (!strcmp(path, "/") || !strncmp(path, "/index.html", 11)) {
            FILE *h = fopen(html_path, "r");
            if (!h) send_text(f, 404, "text/plain", "dashboard file not found on the VM (copy index.html to /tmp)");
            else {
                fprintf(f, "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n");
                char buf[4096]; size_t k;
                while ((k = fread(buf, 1, sizeof buf, h)) > 0) fwrite(buf, 1, k, f);
                fclose(h);
            }
        } else if (!strncmp(path, "/run", 4)) {
            int qnx = M_FULL;
            for (int i = 0; i < M_NMODES; i++) { char key[40]; snprintf(key, sizeof key, "mode=%s&", mode_name[i]); if (strstr(path, key)) qnx = i; }
            int fault = F_NONE;
            for (int i = 0; i <= F_LAST; i++) {
                char key[32]; snprintf(key, sizeof key, "fault=%s", fault_name[i]);
                if (strstr(path, key)) fault = i;
            }
            double at = 8.0; char *q = strstr(path, "at=");
            if (q) at = atof(q + 3);
            if (at < 1.0) at = 1.0;
            if (at > 15.0) at = 15.0;
            run_mission_forked(qnx, fault, at);
            send_run_json(f);
        } else if (!strcmp(path, "/last") && S->nsamp > 0) {
            send_run_json(f);
        } else {
            send_text(f, 404, "text/plain", "not found");
        }
        fclose(f);
    }
}

int main(int argc, char **argv) {
    int is_serve = argc > 1 && !strcmp(argv[1], "serve");
    int is_bench = argc > 4 && !strcmp(argv[1], "bench");
    if (argc < 2 || (!is_serve && !is_bench && mode_from_name(argv[1]) < 0)) {
        fprintf(stderr, "usage: %s MODE [none|kill|segv|hang|leak|hog|bug|corrupt|double|dhang|dnan|dbug] [inject_at_s]\n       %s serve [port] [index.html]\n       %s bench MODE FAULT N [csvheader]\n"
                "MODE: naive rt rt_sup rt_backup qnx qnx_noest qnx_nocrc.  Env: TD_NOISE=scale (default 1), TD_DROPOUT=probability (default 0.01)\n",
                argv[0], argv[0], argv[0]);
        return 1;
    }
    if (getenv("TD_NOISE")) g_noise_scale = atof(getenv("TD_NOISE"));
    if (getenv("TD_DROPOUT")) g_dropout_p = atof(getenv("TD_DROPOUT"));
    const char *name = getenv("TD_SHM") ? getenv("TD_SHM") : "/td_state";
    shm_unlink(name);
    int fd = shm_open(name, O_CREAT | O_RDWR | O_TRUNC, 0600);
    if (fd < 0 || ftruncate(fd, sizeof(shared_t)) < 0) { perror("shm"); return 1; }
    S = mmap(NULL, sizeof(shared_t), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (S == MAP_FAILED) { perror("mmap"); return 1; }
    memset(S, 0, sizeof *S);

    if (is_serve) {
        serve(argc > 2 ? atoi(argv[2]) : 8080, argc > 3 ? argv[3] : "/tmp/index.html");
        return 0;
    }
    if (is_bench) {
        int bq = mode_from_name(argv[2]), bf = -1;
        if (bq < 0) { fprintf(stderr, "unknown mode %s\n", argv[2]); return 1; }
        for (int i = 0; i <= F_LAST; i++) if (!strcmp(argv[3], fault_name[i])) bf = i;
        if (bf < 0) { fprintf(stderr, "unknown fault %s\n", argv[3]); return 1; }
        bench(bq, bf, atoi(argv[4]), argc > 5);
        shm_unlink(name);
        return 0;
    }
    int qnx = mode_from_name(argv[1]);
    int fault = F_NONE;
    if (argc > 2) {
        fault = -1;
        for (int i = 0; i <= F_LAST; i++) if (!strcmp(argv[2], fault_name[i])) fault = i;
        if (fault < 0) { fprintf(stderr, "unknown fault %s\n", argv[2]); return 1; }
    }
    double at = argc > 3 ? atof(argv[3]) : 8.0;
    run_mission_forked(qnx, fault, at);
    shm_unlink(name);
    return 0;
}
