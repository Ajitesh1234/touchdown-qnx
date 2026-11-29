/* touchdown.c - Touchdown step 2: multi-process flight computer.
 *
 * One binary, several roles (each is its own process, forked by the launcher):
 *   sim      plant: advances the booster physics at 1 kHz from the active command
 *   primary  flight controller, 100 Hz, writes command slot 0
 *   backup   hot-standby controller, 100 Hz, writes command slot 1
 *   monitor  safety monitor: watches the primary, switches to the backup on a fault
 *   chaos    fault injector (kill / segv / hang / leak / hog)
 * The launcher (parent) is also the supervisor in "qnx" mode: it restarts any
 * controller or monitor that dies. In "naive" mode there is no monitor, no
 * restart and no real-time priorities: same code, same faults, nothing protecting it.
 *
 * Usage: touchdown qnx|naive [none|kill|segv|hang|leak|hog] [inject_at_sim_seconds]
 * Shared state lives in POSIX shared memory (shm_open + mmap).
 * Educational simulation only. Not flight software.
 * The backup uses the same control law as the primary (separate process, not a
 * separate design); an independently written backup is future work. */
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
#include "booster.h"

enum { R_SIM, R_PRIMARY, R_BACKUP, R_MONITOR, R_CHAOS, R_COUNT };
static const char *role_name[R_COUNT] = { "sim", "primary", "backup", "monitor", "chaos" };
enum { F_NONE, F_KILL, F_SEGV, F_HANG, F_LEAK, F_HOG };
static const char *fault_name[] = { "none", "kill", "segv", "hang", "leak", "hog" };

#define NEVENTS 32
typedef struct { double t; char msg[80]; } event_t;

typedef struct {
    booster_t plant;                   /* written by sim only */
    meas_t meas;                       /* written by sim only */
    volatile int landed;               /* 0 flying, 1 landed, 2 crashed */
    volatile uint64_t ticks;
    volatile double sim_max_late_us;   /* worst wake-up lateness of the sim loop */
    volatile uint64_t sim_misses;      /* wake-ups later than 500 us */

    cmd_t cmd[2];                      /* slot 0 primary, slot 1 backup */
    volatile uint64_t hb[2];           /* heartbeat counters */
    volatile int active;               /* which slot the sim obeys */

    volatile int inject;               /* fault code for the primary to act on */
    int qnx_mode;
    pid_t pid[R_COUNT];
    volatile int restarts;
    volatile unsigned ev_n;
    event_t ev[NEVENTS];
} shared_t;

static shared_t *S;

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
    S->ev[i].t = S->plant.t;
    va_list ap; va_start(ap, fmt);
    vsnprintf(S->ev[i].msg, sizeof S->ev[i].msg, fmt, ap);
    va_end(ap);
}

/* Real-time scheduling is applied only in qnx mode, and only on QNX. */
static void set_sched(int policy, int prio) {
#ifdef __QNX__
    struct sched_param sp; sp.sched_priority = prio;
    pthread_setschedparam(pthread_self(), policy, &sp);
#else
    (void)policy; (void)prio;
#endif
}
static void rt_prio(int prio) {
    if (!S->qnx_mode) return;
    set_sched(SCHED_FIFO, prio);
#ifdef __QNX__
    mlockall(MCL_CURRENT | MCL_FUTURE);
#endif
}

static void role_sim(void) {
    rt_prio(60);
    int64_t next = now_ns();
    while (!S->landed && S->plant.t < 120.0) {
        next += 1000000;
        sleep_until(next);
        double late = (now_ns() - next) / 1000.0;
        if (S->ticks > 200) {
            if (late > S->sim_max_late_us) S->sim_max_late_us = late;
            if (late > 500.0) S->sim_misses++;
        }
        cmd_t c = S->cmd[S->active];
        booster_step(&S->plant, &c, 0.001);
        booster_measure(&S->plant, &S->meas);
        S->landed = S->plant.landed;
        S->ticks++;
    }
}

static void role_ctrl(int idx) {
    rt_prio(idx == 0 ? 52 : 53);   /* backup above primary so a runaway primary cannot starve it */
    int64_t next = now_ns();
    int leaking = 0; size_t leaked = 0;
    while (!S->landed) {
        next += 10000000;
        sleep_until(next);
        if (idx == 0) {
            int f = S->inject;
            if (f) S->inject = 0;
            if (f == F_SEGV) { *(volatile int *)0 = 1; }
            if (f == F_HANG) { for (;;) { } }
            if (f == F_LEAK) leaking = 1;
        }
        if (leaking) {                       /* grows 1 MB per cycle; own budget check */
            char *p = malloc(1 << 20);
            if (p) { memset(p, 1, 1 << 20); leaked += 1 << 20; }
            if (!p || leaked > (64u << 20)) abort();   /* memory budget exceeded */
        }
        meas_t m = S->meas; cmd_t c;
        ctrl_step(&m, &c);
        S->cmd[idx] = c;
        S->hb[idx]++;
    }
}

static void role_monitor(void) {
    rt_prio(56);
    int64_t next = now_ns(), last_change = next;
    uint64_t last_hb = S->hb[0];
    while (!S->landed) {
        next += 10000000;
        sleep_until(next);
        if (S->active != 0) continue;
        uint64_t h = S->hb[0];
        if (h != last_hb) { last_hb = h; last_change = now_ns(); }
        const char *why = NULL;
        if (now_ns() - last_change > 50000000LL) why = "primary heartbeat lost (>50 ms)";
        else if (!isfinite(S->cmd[0].throttle) || !isfinite(S->cmd[0].gimbal))
            why = "primary command not finite";
        if (why) {
            S->active = 1;
            event("MONITOR: %s -> switched to backup, killing primary", why);
            kill(S->pid[R_PRIMARY], SIGKILL);   /* a runaway RT task must be stopped, not just ignored */
        }
    }
}

static void role_chaos(int fault, double at) {
    if (S->qnx_mode) set_sched(SCHED_RR, 10);   /* faults run at ordinary priority */
    while (!S->landed && S->plant.t < at) usleep(10000);
    if (S->landed) return;
    event("CHAOS: inject %s", fault_name[fault]);
    if (fault == F_KILL) kill(S->pid[R_PRIMARY], SIGKILL);
    else if (fault == F_HOG) {
        for (int i = 0; i < 4; i++) if (fork() == 0) { for (;;) { } }
    } else S->inject = fault;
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
    S->pid[role] = p;
    return p;
}

int main(int argc, char **argv) {
    if (argc < 2 || (strcmp(argv[1], "qnx") && strcmp(argv[1], "naive"))) {
        fprintf(stderr, "usage: %s qnx|naive [none|kill|segv|hang|leak|hog] [inject_at_s]\n", argv[0]);
        return 1;
    }
    int qnx = !strcmp(argv[1], "qnx");
    int fault = F_NONE;
    if (argc > 2) {
        fault = -1;
        for (int i = 0; i <= F_HOG; i++) if (!strcmp(argv[2], fault_name[i])) fault = i;
        if (fault < 0) { fprintf(stderr, "unknown fault %s\n", argv[2]); return 1; }
    }
    double at = argc > 3 ? atof(argv[3]) : 8.0;

    const char *name = getenv("TD_SHM") ? getenv("TD_SHM") : "/td_state";
    shm_unlink(name);
    int fd = shm_open(name, O_CREAT | O_RDWR | O_TRUNC, 0600);
    if (fd < 0 || ftruncate(fd, sizeof(shared_t)) < 0) { perror("shm"); return 1; }
    S = mmap(NULL, sizeof(shared_t), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (S == MAP_FAILED) { perror("mmap"); return 1; }
    memset(S, 0, sizeof *S);
    S->qnx_mode = qnx;
    booster_init(&S->plant, 120.0, 1500.0, -80.0);
    booster_measure(&S->plant, &S->meas);

    setpgid(0, 0);                      /* so we can clean up the whole group at the end */
    if (qnx) set_sched(SCHED_FIFO, 57);   /* supervisor must outrank anything it supervises except sim and monitor */
    printf("touchdown: mode=%s fault=%s at=%.1fs\n", qnx ? "QNX (RT priorities, monitor, supervisor)"
           : "NAIVE (no priorities, no monitor, no restart)", fault_name[fault], at);

    spawn_role(R_SIM, 0, 0);
    spawn_role(R_PRIMARY, 0, 0);
    spawn_role(R_BACKUP, 0, 0);
    if (qnx) spawn_role(R_MONITOR, 0, 0);
    if (fault != F_NONE) spawn_role(R_CHAOS, fault, at);

    int64_t t0 = now_ns();
    uint64_t printed = 0;
    while (!S->landed && now_ns() - t0 < 240000000000LL) {
        usleep(50000);
        int st; pid_t p;
        while ((p = waitpid(-1, &st, WNOHANG)) > 0) {
            int r;
            for (r = 0; r < R_COUNT; r++) if (S->pid[r] == p) break;
            if (r == R_COUNT || r == R_CHAOS || r == R_SIM || S->landed) continue;
            char how[32];
            if (WIFSIGNALED(st)) snprintf(how, sizeof how, "signal %d", WTERMSIG(st));
            else snprintf(how, sizeof how, "exit %d", WEXITSTATUS(st));
            if (qnx) {
                S->inject = 0;
                spawn_role(r, 0, 0);
                S->restarts++;
                event("SUPERVISOR: %s died (%s), restarted", role_name[r], how);
            } else {
                event("%s died (%s), nothing restarts it", role_name[r], how);
            }
        }
        if (S->ticks / 500 > printed) {
            printed = S->ticks / 500;
            printf("t=%6.1f z=%7.1f x=%6.1f vz=%6.1f vx=%5.1f th=%6.3f thr=%4.2f fuel=%5.0f ctl=%s\n",
                   S->plant.t, S->plant.z, S->plant.x, S->plant.vz, S->plant.vx,
                   S->plant.theta, S->plant.throttle, S->plant.fuel,
                   S->active ? "BACKUP" : "primary");
        }
    }
    usleep(100000);
    int outcome = S->landed;
    printf("RESULT %s mode=%s fault=%s t=%.2f vz=%.2f vx=%.2f x=%.1f ctl=%s restarts=%d sim_max_late_us=%.1f sim_misses=%llu\n",
           outcome == 1 ? "LANDED" : (outcome == 2 ? "CRASHED" : "TIMEOUT"),
           qnx ? "qnx" : "naive", fault_name[fault], S->plant.t, S->plant.vz, S->plant.vx, S->plant.x,
           S->active ? "backup" : "primary", S->restarts, S->sim_max_late_us,
           (unsigned long long)S->sim_misses);
    unsigned n = S->ev_n < NEVENTS ? S->ev_n : NEVENTS;
    for (unsigned i = 0; i < n; i++) printf("  event t=%6.2f  %s\n", S->ev[i].t, S->ev[i].msg);

    signal(SIGTERM, SIG_IGN);
    kill(0, SIGTERM);                   /* stop children, including any hogs */
    shm_unlink(name);
    return 0;
}
