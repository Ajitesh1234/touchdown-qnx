/*
 * jitter.c - periodic-loop jitter measurement for QNX 8.0
 *
 * Fires a periodic timer that delivers a QNX pulse to this thread and
 * measures how far each wake-up drifts from the ideal period.
 *
 * QNX-specific pieces: ChannelCreate / ConnectAttach (message-passing
 * channel), SIGEV_PULSE_INIT + timer_create (timer delivers a pulse),
 * MsgReceivePulse (wait for the pulse), SCHED_FIFO real-time priority.
 *
 * Usage: jitter [hz] [seconds] [rt|normal] [cpu_hogs]
 *   jitter 1000 5 rt 0       1 kHz, 5 s, real-time priority, no load
 *   jitter 1000 5 normal 2   same loop at default priority, 2 CPU hogs
 *
 * Build:  qcc -Vgcc_ntox86_64 -o jitter jitter.c
 *
 * Educational reference, not certified for safety use.
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <sys/siginfo.h>

#define PULSE_CODE   (_PULSE_CODE_MINAVAIL + 1)
#define MAX_HOGS     8
#define MAX_SAMPLES  200000
#define WARMUP       100
#define RT_PRIORITY  50

static volatile int stop_hogs = 0;

/* Busy loop at default priority: competes for the CPU. */
static void *hog(void *arg)
{
    volatile unsigned long x = 0;
    (void)arg;
    while (!stop_hogs) {
        x++;
    }
    return NULL;
}

static int64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

static int cmp_i64(const void *a, const void *b)
{
    int64_t x = *(const int64_t *)a;
    int64_t y = *(const int64_t *)b;
    return (x > y) - (x < y);
}

int main(int argc, char **argv)
{
    int hz = (argc > 1) ? atoi(argv[1]) : 1000;
    int secs = (argc > 2) ? atoi(argv[2]) : 5;
    const char *mode = (argc > 3) ? argv[3] : "rt";
    int nhog = (argc > 4) ? atoi(argv[4]) : 0;
    int use_rt = (strcmp(mode, "rt") == 0);
    pthread_t hogs[MAX_HOGS];
    int64_t period_ns, *t, *err;
    long long total;
    int n, i, chid, coid, started = 0;
    struct sigevent ev;
    struct itimerspec its;
    struct _pulse pulse;
    timer_t timer_id;

    if (hz < 1 || secs < 1 || nhog < 0 || nhog > MAX_HOGS ||
        (!use_rt && strcmp(mode, "normal") != 0)) {
        fprintf(stderr, "usage: %s [hz] [seconds] [rt|normal] [cpu_hogs 0-%d]\n",
                argv[0], MAX_HOGS);
        return 1;
    }
    total = (long long)hz * secs;
    if (total > MAX_SAMPLES || total <= WARMUP + 10) {
        fprintf(stderr, "hz*seconds must be between %d and %d\n",
                WARMUP + 11, MAX_SAMPLES);
        return 1;
    }
    n = (int)total;
    period_ns = 1000000000LL / hz;

    t = malloc(sizeof(int64_t) * n);
    err = malloc(sizeof(int64_t) * n);
    if (t == NULL || err == NULL) {
        perror("malloc");
        return 1;
    }

    /* Start CPU hogs first, so they keep the default priority. */
    for (i = 0; i < nhog; i++) {
        if (pthread_create(&hogs[i], NULL, hog, NULL) != 0) {
            perror("pthread_create");
            return 1;
        }
        started++;
    }

    /* Raise this thread before creating the timer. */
    if (use_rt) {
        struct sched_param sp;
        int rc;
        memset(&sp, 0, sizeof(sp));
        sp.sched_priority = RT_PRIORITY;
        rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
        if (rc != 0) {
            fprintf(stderr, "pthread_setschedparam failed (rc=%d)\n", rc);
            return 1;
        }
    }
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
        perror("mlockall (continuing)");
    }

    /* FIXED_PRIORITY: the receiving thread keeps its own priority instead
     * of adopting the priority of whoever sent the pulse. */
    chid = ChannelCreate(_NTO_CHF_FIXED_PRIORITY);
    if (chid == -1) {
        perror("ChannelCreate");
        return 1;
    }
    coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    if (coid == -1) {
        perror("ConnectAttach");
        return 1;
    }

    /* In rt mode the pulse itself carries the real-time priority. */
    {
        int pulse_prio = use_rt ? RT_PRIORITY : SIGEV_PULSE_PRIO_INHERIT;
        SIGEV_PULSE_INIT(&ev, coid, pulse_prio, PULSE_CODE, 0);
    }
    if (timer_create(CLOCK_MONOTONIC, &ev, &timer_id) == -1) {
        perror("timer_create");
        return 1;
    }

    its.it_value.tv_sec = period_ns / 1000000000LL;
    its.it_value.tv_nsec = period_ns % 1000000000LL;
    its.it_interval = its.it_value;
    if (timer_settime(timer_id, 0, &its, NULL) == -1) {
        perror("timer_settime");
        return 1;
    }

    for (i = 0; i < n; i++) {
        int rcvid = MsgReceivePulse(chid, &pulse, sizeof(pulse), NULL);
        if (rcvid == -1) {
            perror("MsgReceivePulse");
            n = i;
            break;
        }
        t[i] = now_ns();
    }

    /* Report the priority the loop thread actually ran at. */
    {
        struct sched_param cur;
        int pol = 0;
        if (pthread_getschedparam(pthread_self(), &pol, &cur) == 0) {
            printf("loop thread: policy=%s priority=%d\n",
                   pol == SCHED_FIFO ? "FIFO" : (pol == SCHED_RR ? "RR" : "other"),
                   cur.sched_priority);
        }
    }

    timer_delete(timer_id);
    stop_hogs = 1;
    for (i = 0; i < started; i++) {
        pthread_join(hogs[i], NULL);
    }

    /* Jitter = |measured interval - ideal period|. */
    {
        int cnt = 0, misses = 0;
        int64_t sum = 0, mx = 0, mn = INT64_MAX;
        for (i = WARMUP + 1; i < n; i++) {
            int64_t d = (t[i] - t[i - 1]) - period_ns;
            if (d < 0) {
                d = -d;
            }
            err[cnt++] = d;
            sum += d;
            if (d > mx) mx = d;
            if (d < mn) mn = d;
            if (d > period_ns / 2) misses++;
        }
        if (cnt == 0) {
            fprintf(stderr, "not enough samples\n");
            return 1;
        }
        qsort(err, cnt, sizeof(int64_t), cmp_i64);
        printf("mode=%s hz=%d seconds=%d hogs=%d samples=%d\n",
               mode, hz, secs, nhog, cnt);
        printf("jitter us: min=%.1f avg=%.1f p99=%.1f max=%.1f\n",
               mn / 1000.0, (double)sum / cnt / 1000.0,
               err[(int)((long long)cnt * 99 / 100)] / 1000.0,
               mx / 1000.0);
        printf("deadline misses (jitter > period/2): %d\n", misses);
    }
    free(t);
    free(err);
    return 0;
}
