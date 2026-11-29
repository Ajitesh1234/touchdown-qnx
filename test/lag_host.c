#include <stdio.h>
#include <stdlib.h>
#include "../src/booster.h"
/* physics at 1 kHz, controller only runs every N ms (models a starved controller) */
int main(int argc,char**argv){
  for (int N=1;N<=200;N*= (N<10?5:2)) { }
  int Ns[]={1,5,15,30,60,100,150,250};
  for(int i=0;i<8;i++){
    int N=Ns[i]; booster_t b; booster_init(&b,120,1500,-80); cmd_t c={0,0}; meas_t m; long k=0;
    while(!b.landed&&b.t<120){ if(k%N==0){booster_measure(&b,&m);ctrl_step(&m,&c);} booster_step(&b,&c,0.001); k++; }
    printf("ctrl every %3d ms: %s vz=%.1f vx=%.1f x=%.1f th=%.2f\n",N,b.landed==1?"LANDED ":"CRASHED",b.vz,b.vx,b.x,b.theta);
  }
}
