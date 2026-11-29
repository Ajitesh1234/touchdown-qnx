#include <stdio.h>
#include <stdlib.h>
#include "../src/booster.h"
static double R(void){return rand()/(double)RAND_MAX;}
/* 1) false alarms: primary flying alone, did the envelope trip in runs that landed?
 * 2) silent bug: primary commands zero thrust from t_bug; monitor (100 Hz) switches to backup when the envelope trips. */
int main(void){
  srand(99); int N=300, landed=0, trips=0;
  for(int i=0;i<N;i++){ double x0=-100+200*R(), z0=1200+600*R(), vz0=-60-40*R();
    booster_t b; booster_init(&b,x0,z0,vz0); cmd_t c={0,0}; meas_t m; long k=0; int tr=0;
    while(!b.landed&&b.t<80){ booster_measure(&b,&m); if(k%10==0){ ctrl_step(&m,&c); if(envelope_check(&m)) tr=1; } booster_step(&b,&c,0.001); k++; }
    if(b.landed==1){landed++; trips+=tr;} }
  printf("healthy primary, starts within +-100 m: landed %d/%d, envelope false alarms in landed runs: %d\n",landed,N,trips);
  int ok=0,tot=0; double tsum=0;
  for(int i=0;i<100;i++){ double x0=-100+200*R(), z0=1200+600*R(), vz0=-60-40*R(), tb=4+8*R();
    booster_t b; booster_init(&b,x0,z0,vz0); cmd_t c={0,0}; meas_t m; ctrl_backup_reset(); long k=0; int sw=0; double tsw=0;
    while(!b.landed&&b.t<80){ booster_measure(&b,&m);
      if(k%10==0){ cmd_t p,q; ctrl_step(&m,&p); ctrl_backup_step(&m,&q);
        if(!sw && b.t>tb){ p.throttle=0; p.gimbal=0; }                  /* silent logic bug in the primary */
        if(!sw && b.t>tb && envelope_check(&m)){ sw=1; tsw=b.t-tb; }
        c = sw ? q : p; }
      booster_step(&b,&c,0.001); k++; }
    tot++; if(b.landed==1){ ok++; tsum+=tsw; } }
  printf("silent zero-thrust bug + envelope monitor + backup: landed %d/%d, mean detection delay %.2f s\n",ok,tot,tsum/(ok?ok:1));
}
