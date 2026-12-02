#include <stdio.h>
#include <stdlib.h>
#include "../src/booster.h"
/* which: 0 primary, 1 backup. Runs a landing and, with a shadow controller, measures how long the
 * two controllers' throttle commands disagree by more than 0.35. This measures how DIFFERENT the two
 * designs are. It is not a monitor feature: role_monitor() in src/touchdown.c never compares the two
 * controllers' commands. It supervises the vehicle itself (primary heartbeat, finite command, safety
 * envelope from the filtered state), so it does not depend on either controller being right. */
static void run(int which, double x0, double z0, double vz0) {
    booster_t b; booster_init(&b, x0, z0, vz0); cmd_t c = {0,0}, p, q; meas_t m; ctrl_backup_reset();
    double run_dis = 0, max_dis = 0;
    long k = 0;
    while (!b.landed && b.t < 120) {
        booster_measure(&b, &m);
        if (k % 10 == 0) {                                  /* 100 Hz */
            ctrl_step(&m, &p); ctrl_backup_step(&m, &q);
            c = which ? q : p;
            double d = fabs(p.throttle - q.throttle);
            if (d > 0.35) { run_dis += 0.01; if (run_dis > max_dis) max_dis = run_dis; } else run_dis = 0;
        }
        booster_step(&b, &c, 0.001); k++;
    }
    printf("%s x0=%5.0f z0=%5.0f vz0=%5.0f: %-7s t=%5.2f vz=%5.2f vx=%5.2f x=%6.1f fuel=%4.0f  maxdisagree=%.2fs\n",
           which ? "backup " : "primary", x0, z0, vz0, b.landed == 1 ? "LANDED" : "CRASHED",
           b.t, b.vz, b.vx, b.x, b.fuel, max_dis);
}
int main(void) {
    double cases[][3] = {{120,1500,-80},{-150,1500,-80},{0,1200,-60},{80,1800,-100},{-50,1000,-70},{150,1500,-80}};
    for (int w = 0; w < 2; w++) for (int i = 0; i < 6; i++) run(w, cases[i][0], cases[i][1], cases[i][2]);
    return 0;
}
