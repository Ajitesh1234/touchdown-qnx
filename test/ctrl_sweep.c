#include <stdio.h>
#include <stdlib.h>
#include "../src/booster.h"
/* Held-out random starts (not the ones used for tuning). Reports landing rate for each controller
 * flying alone, and the longest stretch where the two controllers' throttle commands disagree by
 * more than 0.35 while the PRIMARY is flying. That is evidence of controller DIVERSITY (the backup is
 * a separate design, not a copy), not of a cross-check: role_monitor() in src/touchdown.c does not
 * compare the two controllers' commands. It uses independent vehicle-state supervision: primary
 * heartbeat, finite command, and the safety envelope judged from the filtered vehicle state. */
static double R(void){return rand()/(double)RAND_MAX;}
int main(void){
  srand(12345); int N=300, lp=0, lb=0; double worst=0; int fp=0;
  for(int i=0;i<N;i++){
    double x0=-150+300*R(), z0=1000+800*R(), vz0=-60-40*R();
    for(int w=0;w<2;w++){
      booster_t b; booster_init(&b,x0,z0,vz0); cmd_t c={0,0},p,q; meas_t m; ctrl_backup_reset(); long k=0; double run=0,mx=0;
      while(!b.landed&&b.t<80){ booster_measure(&b,&m);
        if(k%10==0){ ctrl_step(&m,&p); ctrl_backup_step(&m,&q); c=w?q:p;
          if(!w){ if(fabs(p.throttle-q.throttle)>0.35){run+=0.01; if(run>mx)mx=run;} else run=0; } }
        booster_step(&b,&c,0.001); k++; }
      if(w==0){ lp+=(b.landed==1); if(mx>worst)worst=mx; if(mx>0.15)fp++; } else lb+=(b.landed==1);
    }
  }
  printf("held-out %d starts: primary landed %d, backup landed %d\n",N,lp,lb);
  printf("worst throttle disagreement streak while primary flies: %.2f s; runs over 0.15 s: %d\n",worst,fp);
}
