#include <stdio.h>
#include <stdlib.h>
#include "../src/noise.h"
#include "../src/estimator.h"
/* Same 300 held-out starts as ctrl_sweep.c. Each controller flies alone three ways:
 * exact state, raw noisy sensors, noisy sensors through the estimator. */
static double R(void){return rand()/(double)RAND_MAX;}
int main(void){
  srand(12345); int N=300; int land[2][3]={{0}}; double vzsum[2][3]={{0}};
  for(int i=0;i<N;i++){
    double x0=-150+300*R(), z0=1000+800*R(), vz0=-60-40*R();
    for(int w=0;w<2;w++) for(int mode=0;mode<3;mode++){
      booster_t b; booster_init(&b,x0,z0,vz0); cmd_t c={0,0}; meas_t m,truth,nz,es; ctrl_backup_reset();
      sensor_t sn; sensor_init(&sn,1234567u+i); est_t e={0}; long k=0; meas_t last; booster_measure(&b,&last);
      while(!b.landed&&b.t<80){
        if(k%10==0){ booster_measure(&b,&truth);
          int ok = sensor_read(&sn,&truth,0.01,&nz);
          if(mode==0) m=truth;
          else if(mode==1){ if(ok) last=nz; m=last; }
          else { if(!est_update(&e, ok?&nz:NULL, 0.01, &es)) es=truth; m=es; }
          if(w) ctrl_backup_step(&m,&c); else ctrl_step(&m,&c); }
        booster_step(&b,&c,0.001); k++; }
      if(b.landed==1){land[w][mode]++; } vzsum[w][mode]+=fabs(b.vz);
    }
  }
  const char*nm[3]={"exact","raw noisy","estimated"};
  for(int w=0;w<2;w++) for(int m=0;m<3;m++) printf("%s controller, %-9s: landed %3d/%d  mean |touchdown vz| %.2f\n",w?"backup ":"primary",nm[m],land[w][m],N,vzsum[w][m]/N);
}
