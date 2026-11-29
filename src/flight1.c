/* flight1.c - step 1 of Touchdown: booster physics + landing controller in one
 * process, driven by a 1 kHz QNX timer pulse (same pattern as jitter.c).
 * Usage: flight1 [rt|normal] [cpu_hogs] [x0] [z0] [vz0]
 * Prints one line every 0.5 s of simulated time and a final RESULT line.
 * Educational simulation only. Not flight software. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <pthread.h>
#include <sched.h>
#include <sys/neutrino.h>
#include <sys/siginfo.h>
#include <sys/mman.h>
#include "booster.h"

#define RT_PRIORITY 50
#define PULSE_CODE  (_PULSE_CODE_MINAVAIL + 1)
#define MAX_HOGS 8

static void *hog(void *arg) { (void)arg; volatile unsigned long n = 0; for (;;) n++; return NULL; }

int main(int argc, char **argv) {
    int use_rt = !(argc > 1 && strcmp(argv[1], "normal") == 0);
    int hogs = argc > 2 ? atoi(argv[2]) : 0;
    double x0 = argc > 3 ? atof(argv[3]) : 120.0;
    double z0 = argc > 4 ? atof(argv[4]) : 1500.0;
    double vz0 = argc > 5 ? atof(argv[5]) : -80.0;
    if (hogs > MAX_HOGS) hogs = MAX_HOGS;

    for (int i = 0; i < hogs; i++) {
        pthread_t t; pthread_create(&t, NULL, hog, NULL);
    }
    if (use_rt) {
        struct sched_param sp; sp.sched_priority = RT_PRIORITY;
        pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
        mlockall(MCL_CURRENT | MCL_FUTURE);
    }

    int chid = ChannelCreate(_NTO_CHF_FIXED_PRIORITY);
    int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    struct sigevent ev;
    int pulse_prio = use_rt ? RT_PRIORITY : SIGEV_PULSE_PRIO_INHERIT;
    SIGEV_PULSE_INIT(&ev, coid, pulse_prio, PULSE_CODE, 0);
    timer_t tid; timer_create(CLOCK_MONOTONIC, &ev, &tid);
    struct itimerspec its = { {0, 1000000}, {0, 1000000} };
    timer_settime(tid, 0, &its, NULL);

    struct sched_param cur; int pol; pthread_getschedparam(pthread_self(), &pol, &cur);
    printf("loop thread: policy=%s priority=%d\n", pol == SCHED_FIFO ? "FIFO" : "other", cur.sched_priority);

    booster_t b; booster_init(&b, x0, z0, vz0);
    cmd_t c = {0, 0}; meas_t m;
    struct _pulse pulse;
    struct timespec prev, now;
    clock_gettime(CLOCK_MONOTONIC, &prev);
    double max_jit_us = 0; long ticks = 0, misses = 0;

    while (!b.landed && b.t < 120.0) {
        MsgReceivePulse(chid, &pulse, sizeof pulse, NULL);
        clock_gettime(CLOCK_MONOTONIC, &now);
        double iv = (now.tv_sec - prev.tv_sec) * 1e6 + (now.tv_nsec - prev.tv_nsec) / 1e3;
        prev = now;
        if (ticks > 100) {
            double j = fabs(iv - 1000.0);
            if (j > max_jit_us) max_jit_us = j;
            if (j > 500.0) misses++;
        }
        booster_measure(&b, &m);
        ctrl_step(&m, &c);
        booster_step(&b, &c, 0.001);
        if (++ticks % 500 == 0)
            printf("t=%6.1f z=%7.1f x=%6.1f vz=%6.1f vx=%5.1f th=%6.3f thr=%4.2f fuel=%5.0f\n",
                   b.t, b.z, b.x, b.vz, b.vx, b.theta, b.throttle, b.fuel);
    }
    printf("RESULT %s t=%.2f vz=%.2f vx=%.2f x=%.1f maxjitter_us=%.1f misses=%ld\n",
           b.landed == 1 ? "LANDED" : (b.landed == 2 ? "CRASHED" : "TIMEOUT"),
           b.t, b.vz, b.vx, b.x, max_jit_us, misses);
    return 0;
}
