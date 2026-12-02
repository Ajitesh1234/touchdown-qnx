/* inst_host.c - host-only closed-loop check of the instrument plant: each controller alone, no processes, no faults.
 * Runs the sensor model and estimator at 100 Hz like the real roles do. This is a model test on a normal PC,
 * not a QNX result.   build: gcc -O2 -DPLANT_INSTRUMENT -o inst_host test/inst_host.c -lm
 * usage: inst_host [which 0=primary 1=backup] [noise_scale] [dropout_p] [scenario_seed]
 * The ablation uses scenario seed 12345; pass another seed for a held-out check of the controller tuning. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include "../src/plant.h"

static int run(int which, const double scn[3], double *peak, double *tend, int *code) {
    plant_t p; plant_init(&p, scn);
    sensor_t s; sensor_init(&s, 12345u);
    est_t e = {0}; meas_t last, truth, em, raw; cmd_t c = {0}; int have = 0;
    ctrl_backup_reset();
    long k = 0;
    while (!p.landed && p.t < PLANT_T_MAX) {
        if (k % 10 == 0) {
            plant_measure(&p, &truth);
            int ok = sensor_read(&s, &truth, 0.01, &raw);
            if (ok) last = raw;
            (void)last;
            if (est_update(&e, ok ? &raw : NULL, 0.01, &em)) { if (which) ctrl_backup_step(&em, &c); else ctrl_primary(&em, &c); have = 1; }
        }
        (void)have;
        plant_step(&p, &c, 0.001); k++;
    }
    *peak = p.peak_force; *tend = p.t; *code = p.landed;
    return p.landed;
}

int main(int argc, char **argv) {
    int which = argc > 1 ? atoi(argv[1]) : 0;
    if (argc > 2) g_noise_scale = atof(argv[2]);
    if (argc > 3) g_dropout_p = atof(argv[3]);
    unsigned seed = argc > 4 ? (unsigned)atoi(argv[4]) : 12345; int n[4] = {0}; double worst = 0, tmax = 0;
    for (int i = 0; i < 300; i++) {
        double scn[3], at; plant_bench_scenario(&seed, scn, &at);
        double peak, t; int code;
        run(which, scn, &peak, &t, &code);
        n[code]++; if (peak > worst) worst = peak; if (t > tmax && code == 1) tmax = t;
        if (code != 1 && i < 400) printf("  case %d surf=%.1f k=%.3f x0=%.1f -> %s peak=%.2f t=%.1f\n", i, scn[0], scn[1], scn[2], plant_outcome(code), peak, t);
    }
    printf("%s controller, noise x%.1f dropout %.2f: COMPLETED %d  DAMAGE %d  SAFE_STOP %d  TIMEOUT %d  worst peak force %.2f N  slowest completion %.1f s\n",
           which ? "backup" : "primary", g_noise_scale, g_dropout_p, n[1], n[2], n[3], n[0], worst, tmax);
    return 0;
}
