/* rocket_ctl.c - flight controller client that uses ONLY the device files served by rocket_rm:
 *   open("/dev/rocket/imu"), read() a CRC-checked sensor packet, run the estimator and the landing controller,
 *   write() a CRC-sealed command packet to "/dev/rocket/gimbal", and devctl() for status.
 * Usage:  rocket_ctl selftest     checks reads, a good write, a corrupted write and a stale write
 *         rocket_ctl fly          flies a full landing at 100 Hz and prints the result
 * Build:  build.bat rocket_ctl -lm      Educational simulation only. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <math.h>
#include <sys/types.h>
#include <sys/stat.h>
#ifdef __QNX__
#include <devctl.h>
#endif
#include "rocket_dev.h"
#include "estimator.h"

static int64_t now_ns(void) { struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec; }

static uint32_t last_imu_seq;

/* Beyond the CRC: the sequence must advance, the timestamp must be fresh, and a valid sample must hold finite numbers. */
static int read_imu(int fd, imu_packet_t *p) {
    ssize_t n = read(fd, p, sizeof *p);
    if (n != (ssize_t)sizeof *p) return -1;
    if (p->crc != imu_crc(p)) return -2;           /* corrupted in transit */
    if (p->seq <= last_imu_seq) return -3;         /* repeated or out-of-order sample */
    int64_t tnow = now_ns();                       /* compare against bounds; never subtract an untrusted int64 */
    if (p->ts_ns < tnow - 100000000LL || p->ts_ns > tnow + 50000000LL) return -4;   /* stale or future timestamp */
    if (p->valid != 0 && p->valid != 1) return -6;  /* flag must be exactly 0 or 1 */
    if (p->valid && !(isfinite(p->z) && isfinite(p->vz) && isfinite(p->x) && isfinite(p->vx) && isfinite(p->theta) && isfinite(p->omega))) return -5;
    last_imu_seq = p->seq;
    return 0;
}

/* Seal and write one command packet with an explicit timestamp (tests pass stale, future and extreme values). */
static int write_pkt(int fd, uint32_t seq, double throttle, double gimbal, int64_t ts_ns, int corrupt) {
    gimbal_packet_t g; memset(&g, 0, sizeof g);
    g.seq = seq; g.ts_ns = ts_ns; g.throttle = throttle; g.gimbal = gimbal;
    g.crc = gimbal_crc(&g);
    if (corrupt) ((unsigned char *)&g)[offsetof(gimbal_packet_t, throttle) + 7] ^= 0x40;   /* bit flip after sealing */
    return write(fd, &g, sizeof g) == (ssize_t)sizeof g ? 0 : -1;
}
static int write_cmd(int fd, uint32_t seq, const cmd_t *c, int corrupt) { return write_pkt(fd, seq, c->throttle, c->gimbal, now_ns(), corrupt); }

static int get_state(int fd, rocket_state_t *s) {
#ifdef __QNX__
    return devctl(fd, DCMD_ROCKET_GET_STATE, s, sizeof *s, NULL);
#else
    (void)fd; (void)s; return -1;
#endif
}

static int selftest(int imu, int gim) {
    int fails = 0;
    imu_packet_t p;
    int r = read_imu(imu, &p);
    printf("read imu           : %s (seq %u, valid %d, z=%.1f m, vz=%.1f m/s)\n", r == 0 ? "ok, CRC good" : "FAILED", p.seq, p.valid, p.z, p.vz);
    fails += r != 0;
    cmd_t c = { 0.0, 0.0 };
    r = write_cmd(gim, 1, &c, 0);
    printf("write good packet  : %s\n", r == 0 ? "accepted" : "REJECTED (unexpected)");
    fails += r != 0;
    r = write_cmd(gim, 2, &c, 1);
    printf("write corrupt pkt  : %s (errno %d %s)\n", r != 0 ? "rejected, as it should be" : "ACCEPTED (unexpected)", errno, r != 0 ? strerror(errno) : "");
    fails += r == 0;
    r = write_cmd(gim, 1, &c, 0);
    printf("write stale seq    : %s\n", r != 0 ? "rejected, as it should be" : "ACCEPTED (unexpected)");
    fails += r == 0;
    const char *txt = "0.0 0.0";
    r = write(gim, txt, strlen(txt)) == (ssize_t)strlen(txt) ? 0 : -1;
    printf("write text command : %s\n", r == 0 ? "accepted" : "REJECTED (unexpected)");
    fails += r != 0;
    /* values that pass the CRC but must still be refused (each is correctly sealed; seq 3 is reused because rejects do not consume it) */
    struct { const char *name; double th, gi; int64_t off; int is_abs; } bad[] = {
        { "write NaN throttle  ", NAN, 0.0, 0 },       { "write NaN gimbal    ", 0.0, NAN, 0 },
        { "write inf throttle  ", INFINITY, 0.0, 0 },  { "write throttle 1.5  ", 1.5, 0.0, 0 },
        { "write throttle -0.2 ", -0.2, 0.0, 0 },      { "write gimbal 0.3    ", 0.5, 0.3, 0 },
        { "write stale ts 1 s  ", 0.5, 0.0, -1000000000LL },
        { "write future ts 1 s ", 0.5, 0.0, 1000000000LL },
        { "write ts INT64_MIN  ", 0.5, 0.0, INT64_MIN, 1 },
        { "write ts INT64_MAX  ", 0.5, 0.0, INT64_MAX, 1 },
    };
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        r = write_pkt(gim, 3, bad[i].th, bad[i].gi, bad[i].is_abs ? bad[i].off : now_ns() + bad[i].off, 0);
        printf("%s: %s\n", bad[i].name, r != 0 ? "rejected, as it should be" : "ACCEPTED (unexpected)");
        fails += r == 0;
    }
    const char *bad_txt[] = { "nan 0", "0.5 inf", "2.0 0.0", "0.5 0.0 junk", "0.5", "abc def", "0.5 0.9" };
    for (unsigned i = 0; i < sizeof bad_txt / sizeof bad_txt[0]; i++) {
        r = write(gim, bad_txt[i], strlen(bad_txt[i])) == (ssize_t)strlen(bad_txt[i]) ? 0 : -1;
        printf("text \"%-12s\": %s\n", bad_txt[i], r != 0 ? "rejected, as it should be" : "ACCEPTED (unexpected)");
        fails += r == 0;
    }
    r = write_pkt(gim, 3, 0.5, 0.01, now_ns(), 0);
    printf("write good seq 3   : %s (the rejects above did not consume it)\n", r == 0 ? "accepted" : "REJECTED (unexpected)");
    fails += r != 0;
#ifdef __QNX__
    {   rocket_reset_t bad_rs[] = { { NAN, 1500.0, -80.0 }, { 120.0, -5.0, -80.0 }, { 120.0, 1500.0, 50.0 }, { 1e9, 1500.0, -80.0 }, { 120.0, INFINITY, -80.0 } };
        for (unsigned i = 0; i < sizeof bad_rs / sizeof bad_rs[0]; i++) {
            r = devctl(gim, DCMD_ROCKET_RESET, &bad_rs[i], sizeof bad_rs[i], NULL);
            printf("devctl bad reset %u : %s\n", i, r != 0 ? "rejected, as it should be" : "ACCEPTED (unexpected)");
            fails += r == 0;
        }
    }
#endif
    rocket_state_t s;
    if (get_state(imu, &s) == 0)
        { printf("devctl state       : imu_reads=%llu gimbal_writes=%llu crc_rejects=%llu stale_rejects=%llu range_rejects=%llu\n",
               (unsigned long long)s.imu_reads, (unsigned long long)s.gimbal_writes,
               (unsigned long long)s.crc_rejects, (unsigned long long)s.stale_rejects, (unsigned long long)s.range_rejects);
        int fin = isfinite(s.throttle) && isfinite(s.gimbal) && isfinite(s.z) && isfinite(s.vz);
        printf("plant state finite : %s\n", fin ? "yes, nothing leaked into the physics" : "NO (unexpected)");
        fails += !fin; }
    else { printf("devctl state       : FAILED (%s)\n", strerror(errno)); fails++; }
    printf("SELFTEST %s\n", fails ? "FAILED" : "PASSED");
    return fails != 0;
}

static int fly(int imu, int gim) {
#ifdef __QNX__
    rocket_reset_t rs = { 120.0, 1500.0, -80.0 };
    if (devctl(gim, DCMD_ROCKET_RESET, &rs, sizeof rs, NULL) != 0) { perror("devctl reset"); return 1; }
#endif
    est_t est; memset(&est, 0, sizeof est);
    meas_t m, em; memset(&em, 0, sizeof em);
    uint32_t seq = 0; int64_t next = now_ns(); unsigned bad = 0, drops = 0;
    rocket_state_t s; memset(&s, 0, sizeof s);
    double worst_loop_us = 0;
    for (int i = 0; i < 20000; i++) {                      /* 200 s at 100 Hz is far more than a landing needs */
        next += 10000000;
        struct timespec ts = { (time_t)(next / 1000000000LL), (long)(next % 1000000000LL) };
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
        int64_t t0 = now_ns();
        imu_packet_t p;
        int r = read_imu(imu, &p);
        if (r == 0 && p.valid) { m.z = p.z; m.vz = p.vz; m.x = p.x; m.vx = p.vx; m.theta = p.theta; m.omega = p.omega; }
        if (r != 0) bad++; else if (!p.valid) drops++;
        if (!est_update(&est, (r == 0 && p.valid) ? &m : NULL, 0.01, &em)) continue;
        cmd_t c; ctrl_step(&em, &c);
        if (write_cmd(gim, ++seq, &c, 0) != 0) bad++;
        double lp = (now_ns() - t0) / 1000.0;
        if (i > 40 && lp > worst_loop_us) worst_loop_us = lp;
        if (i % 50 == 0 && get_state(imu, &s) == 0 && s.landed) break;
        if (i % 50 == 0 && get_state(imu, &s) == 0 && i % 500 == 0)
            printf("t=%6.1f z=%7.1f vz=%6.1f thr=%4.2f\n", s.t, s.z, s.vz, s.throttle);
    }
    get_state(imu, &s);
    printf("RESULT %s via /dev/rocket/*  t=%.2f vz=%.2f vx=%.2f x=%.1f imu_reads=%llu gimbal_writes=%llu crc_rejects=%llu dropouts_seen=%u bad_reads=%u worst_loop_us=%.0f\n",
           s.landed == 1 ? "LANDED" : (s.landed == 2 ? "CRASHED" : "TIMEOUT"), s.t, s.vz, s.vx, s.x,
           (unsigned long long)s.imu_reads, (unsigned long long)s.gimbal_writes, (unsigned long long)s.crc_rejects, drops, bad, worst_loop_us);
    return s.landed == 1 ? 0 : 1;
}

int main(int argc, char **argv) {
    if (argc < 2 || (strcmp(argv[1], "selftest") && strcmp(argv[1], "fly"))) { fprintf(stderr, "usage: %s selftest|fly\n", argv[0]); return 2; }
    int imu = open(ROCKET_IMU_PATH, O_RDONLY);
    if (imu < 0) { perror("open " ROCKET_IMU_PATH " (is rocket_rm running?)"); return 1; }
    int gim = open(ROCKET_GIMBAL_PATH, O_WRONLY);
    if (gim < 0) { perror("open " ROCKET_GIMBAL_PATH); return 1; }
    return !strcmp(argv[1], "selftest") ? selftest(imu, gim) : fly(imu, gim);
}
