#include <stdio.h>
#include <stdlib.h>
#include "../src/noise.h"
#include "../src/estimator.h"
/* Estimation error vs truth along primary flights: RMS of raw sensor error and of the estimator's error. */
static double R(void){return rand()/(double)RAND_MAX;}
int main(void){
  srand(777); double sr[6]={0},se[6]={0}; long n=0;
  for(int i=0;i<40;i++){
    booster_t b; booster_init(&b,-100+200*R(),1200+600*R(),-60-40*R()); cmd_t c={0,0}; meas_t t,nz,es,last; booster_measure(&b,&last);
    sensor_t sn; sensor_init(&sn,99u+i); est_t e={0}; long k=0;
    while(!b.landed&&b.t<80){
      if(k%10==0){ booster_measure(&b,&t); int ok=sensor_read(&sn,&t,0.01,&nz); if(ok) last=nz;
        if(!est_update(&e,ok?&nz:NULL,0.01,&es)) es=t; ctrl_step(&es,&c);
        double r[6]={last.z-t.z,last.vz-t.vz,last.x-t.x,last.vx-t.vx,last.theta-t.theta,last.omega-t.omega};
        double q[6]={es.z-t.z,es.vz-t.vz,es.x-t.x,es.vx-t.vx,es.theta-t.theta,es.omega-t.omega};
        for(int j=0;j<6;j++){sr[j]+=r[j]*r[j];se[j]+=q[j]*q[j];} n++; }
      booster_step(&b,&c,0.001); k++; }
  }
  const char*nm[6]={"altitude m","vert speed m/s","lateral m","lateral speed m/s","tilt rad","gyro rate rad/s"};
  for(int j=0;j<6;j++) printf("%-18s raw RMS %.4f   estimated RMS %.4f\n",nm[j],sqrt(sr[j]/n),sqrt(se[j]/n));
}
