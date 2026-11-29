#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../src/booster.h"
/* usage: sim_host [x0] [z0] [vz0] [mode]  mode: ok | freeze (controller stops at t=freeze_t) | nofuel */
int main(int argc, char **argv) {
    double x0 = argc>1?atof(argv[1]):120, z0 = argc>2?atof(argv[2]):1500, vz0 = argc>3?atof(argv[3]):-80;
    const char *mode = argc>4?argv[4]:"ok";
    double tfreeze = argc>5?atof(argv[5]):10;
    booster_t b; booster_init(&b, x0, z0, vz0);
    cmd_t c = {0,0}; meas_t m;
    int step = 0;
    while (!b.landed && b.t < 200) {
        booster_measure(&b, &m);
        if (!(strcmp(mode,"freeze")==0 && b.t > tfreeze)) ctrl_step(&m, &c); /* else hold last cmd */
        booster_step(&b, &c, 0.001);
        if (step++ % 5000 == 0)
            printf("t=%6.2f z=%7.1f x=%6.1f vz=%6.1f vx=%5.1f th=%5.3f thr=%4.2f fuel=%6.0f\n",
                   b.t,b.z,b.x,b.vz,b.vx,b.theta,b.throttle,b.fuel);
    }
    printf("RESULT %s t=%.2f vz=%.2f vx=%.2f x=%.1f theta=%.3f fuel=%.0f\n",
           b.landed==1?"LANDED":"CRASHED", b.t, b.vz, b.vx, b.x, b.theta, b.fuel);
    return 0;
}
