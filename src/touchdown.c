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
 * Usage: touchdown qnx|naive [none|kill|segv|hang|leak|hog|bug] [inject_at_sim_seconds]
 *        touchdown serve [port] [dashboard.html]   (web server: GET / , /run?mode=..&fault=..&at=.. , /last)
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
#include <sys/socket.h>
#include <netinet/in.h>
#include "booster.h"

enum { R_SIM, R_PRIMARY, R_BACKUP, R_MONITOR, R_CHAOS, R_COUNT };
static const char *role_name[R_COUNT] = { "sim", "primary", "backup", "monitor", "chaos" };
enum { F_NONE, F_KILL, F_SEGV, F_HANG, F_LEAK, F_HOG, F_BUG };
static const char *fault_name[] = { "none", "kill", "segv", "hang", "leak", "hog", "bug" };

#define NEVENTS 32
typedef struct { double t; char msg[128]; } event_t;

#define MAXSAMP 4096
typedef struct { float t, x, z, vx, vz, th, thr, gim, fuel; int act; } sample_t;

typedef struct {
    booster_t plant;                   /* written by sim only */
    meas_t meas;                       /* written by sim only */
    volatile int landed;               /* 0 flying, 1 landed, 2 crashed */
    volatile uint64_t ticks;
    volatile double sim_max_jit_us;    /* worst |interval - 1 ms| of the sim loop */
    volatile uint64_t sim_misses;      /* intervals off by more than 500 us */
    volatile int nsamp;                /* samples recorded (every 50 sim ms) */
    sample_t samp[MAXSAMP];
    int fault; double at;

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

static void record_sample(void) {
    if (S->nsamp >= MAXSAMP) return;
    sample_t *p = &S->samp[S->nsamp];
    p->t = S->plant.t; p->x = S->plant.x; p->z = S->plant.z; p->vx = S->plant.vx; p->vz = S->plant.vz;
    p->th = S->plant.theta; p->thr = S->plant.throttle; p->gim = S->plant.gimbal;
    p->fuel = S->plant.fuel; p->act = S->active;
    S->nsamp++;
}

static void role_sim(void) {
    rt_prio(60);
    int64_t next = now_ns(), prev = 0;
    record_sample();
    while (!S->landed && S->plant.t < 120.0) {
        next += 1000000;
        sleep_until(next);
        int64_t n = now_ns();
        if (prev && S->ticks > 200) {
            double j = fabs((n - prev) / 1000.0 - 1000.0);
            if (j > S->sim_max_jit_us) S->sim_max_jit_us = j;
            if (j > 500.0) S->sim_misses++;
        }
        prev = n;
        cmd_t c = S->cmd[S->active];
        booster_step(&S->plant, &c, 0.001);
        booster_measure(&S->plant, &S->meas);
        S->landed = S->plant.landed;
        S->ticks++;
        if (S->ticks % 50 == 0) record_sample();
    }
    record_sample();
}

static void role_ctrl(int idx) {
    rt_prio(idx == 0 ? 52 : 53);   /* backup above primary so a runaway primary cannot starve it */
    int64_t next = now_ns();
    int leaking = 0, bugged = 0; size_t leaked = 0;
    ctrl_backup_reset();
    while (!S->landed) {
        next += 10000000;
        sleep_until(next);
        if (idx == 0) {
            int f = S->inject;
            if (f) S->inject = 0;
            if (f == F_SEGV) { *(volatile int *)0 = 1; }
            if (f == F_HANG) { for (;;) { } }
            if (f == F_LEAK) leaking = 1;
            if (f == F_BUG) bugged = 1;      /* silent logic bug: keeps running, commands zero thrust */
        }
        if (leaking) {                       /* grows 1 MB per cycle; own budget check */
            char *p = malloc(1 << 20);
            if (p) { memset(p, 1, 1 << 20); leaked += 1 << 20; }
            if (!p || leaked > (64u << 20)) abort();   /* memory budget exceeded */
        }
        meas_t m = S->meas; cmd_t c;
        if (idx == 0) ctrl_step(&m, &c); else ctrl_backup_step(&m, &c);   /* two independent designs */
        if (idx == 0 && bugged) { c.throttle = 0.0; c.gimbal = 0.0; }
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
        meas_t mm = S->meas; int env = envelope_check(&mm);
        if (now_ns() - last_change > 50000000LL) why = "primary heartbeat lost (>50 ms)";
        else if (!isfinite(S->cmd[0].throttle) || !isfinite(S->cmd[0].gimbal))
            why = "primary command not finite";
        else if (env == ENV_CLIMBING) why = "vehicle outside safety envelope (climbing)";
        else if (env == ENV_TILT) why = "vehicle outside safety envelope (tilt)";
        else if (env == ENV_CANNOT_STOP) why = "vehicle outside safety envelope (cannot stop in time)";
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

static void run_mission(int qnx, int fault, double at) {
    memset(S, 0, sizeof *S);
    S->qnx_mode = qnx; S->fault = fault; S->at = at;
    booster_init(&S->plant, 120.0, 1500.0, -80.0);
    booster_measure(&S->plant, &S->meas);

    setpgid(0, 0);                      /* own process group, so cleanup cannot hit the server */
    if (qnx) set_sched(SCHED_FIFO, 57); /* supervisor outranks everything it supervises except sim and monitor */
    printf("touchdown: mode=%s fault=%s at=%.1fs\n", qnx ? "QNX (RT priorities, monitor, supervisor)"
           : "NAIVE (no priorities, no monitor, no restart)", fault_name[fault], at);

    spawn_role(R_SIM, 0, 0);
    spawn_role(R_PRIMARY, 0, 0);
    spawn_role(R_BACKUP, 0, 0);
    if (qnx) spawn_role(R_MONITOR, 0, 0);
    if (fault != F_NONE) spawn_role(R_CHAOS, fault, at);

    int64_t t0 = now_ns();
    uint64_t printed = 0;
    while (!S->landed && now_ns() - t0 < 60000000000LL) {
        usleep(10000);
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
    printf("RESULT %s mode=%s fault=%s t=%.2f vz=%.2f vx=%.2f x=%.1f ctl=%s restarts=%d sim_max_jitter_us=%.1f sim_misses=%llu\n",
           outcome == 1 ? "LANDED" : (outcome == 2 ? "CRASHED" : "TIMEOUT"),
           qnx ? "qnx" : "naive", fault_name[fault], S->plant.t, S->plant.vz, S->plant.vx, S->plant.x,
           S->active ? "backup" : "primary", S->restarts, S->sim_max_jit_us,
           (unsigned long long)S->sim_misses);
    unsigned n = S->ev_n < NEVENTS ? S->ev_n : NEVENTS;
    for (unsigned i = 0; i < n; i++) printf("  event t=%6.2f  %s\n", S->ev[i].t, S->ev[i].msg);
    fflush(stdout);
    signal(SIGTERM, SIG_IGN);
    kill(0, SIGTERM);                   /* stop children, including any hogs */
}

/* Runs one mission in a child process so the caller (server) is never in its group. */
static void run_mission_forked(int qnx, int fault, double at) {
    pid_t p = fork();
    if (p == 0) { run_mission(qnx, fault, at); fflush(stdout); _exit(0); }
    int st; waitpid(p, &st, 0);
}

static void json_str(FILE *f, const char *s) {
    fputc('"', f);
    for (; *s; s++) { if (*s == '"' || *s == '\\') fputc('\\', f); fputc(*s, f); }
    fputc('"', f);
}

static void send_run_json(FILE *f) {
    const char *res = S->landed == 1 ? "LANDED" : (S->landed == 2 ? "CRASHED" : "TIMEOUT");
    fprintf(f, "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\n"
               "Cache-Control: no-store\r\nConnection: close\r\n\r\n");
    fprintf(f, "{\"mode\":\"%s\",\"fault\":\"%s\",\"at\":%.1f,\"result\":\"%s\",\"t\":%.2f,\"vz\":%.2f,\"vx\":%.2f,"
               "\"x\":%.1f,\"restarts\":%d,\"ctl\":\"%s\",\"jit_max_us\":%.1f,\"jit_miss\":%llu,\"ticks\":%llu,\"samples\":[",
            S->qnx_mode ? "qnx" : "naive", fault_name[S->fault], S->at, res, S->plant.t, S->plant.vz,
            S->plant.vx, S->plant.x, S->restarts, S->active ? "backup" : "primary", S->sim_max_jit_us,
            (unsigned long long)S->sim_misses, (unsigned long long)S->ticks);
    for (int i = 0; i < S->nsamp; i++) {
        sample_t *p = &S->samp[i];
        fprintf(f, "%s[%.3f,%.1f,%.1f,%.2f,%.2f,%.4f,%.3f,%.4f,%.0f,%d]", i ? "," : "",
                p->t, p->x, p->z, p->vx, p->vz, p->th, p->thr, p->gim, p->fuel, p->act);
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
            int qnx = strstr(path, "mode=naive") ? 0 : 1;
            int fault = F_NONE;
            for (int i = 0; i <= F_BUG; i++) {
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
    if (argc < 2 || (!is_serve && strcmp(argv[1], "qnx") && strcmp(argv[1], "naive"))) {
        fprintf(stderr, "usage: %s qnx|naive [none|kill|segv|hang|leak|hog|bug] [inject_at_s]\n       %s serve [port] [index.html]\n",
                argv[0], argv[0]);
        return 1;
    }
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
    int qnx = !strcmp(argv[1], "qnx");
    int fault = F_NONE;
    if (argc > 2) {
        fault = -1;
        for (int i = 0; i <= F_BUG; i++) if (!strcmp(argv[2], fault_name[i])) fault = i;
        if (fault < 0) { fprintf(stderr, "unknown fault %s\n", argv[2]); return 1; }
    }
    double at = argc > 3 ? atof(argv[3]) : 8.0;
    run_mission_forked(qnx, fault, at);
    shm_unlink(name);
    return 0;
}
