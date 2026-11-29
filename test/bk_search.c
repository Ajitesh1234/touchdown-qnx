#include <stdio.h>
#include <stdlib.h>
#include "../src/booster.h"
static int land(double x0,double z0,double vz0){
  booster_t b; booster_init(&b,x0,z0,vz0); cmd_t c={0,0}; meas_t m; ctrl_backup_reset(); long k=0;
  while(!b.landed&&b.t<80){ booster_measure(&b,&m); if(k%10==0) ctrl_backup_step(&m,&c); booster_step(&b,&c,0.001); k++; }
  return b.landed==1; }
static double R(){return rand()/(double)RAND_MAX;}
static int score(void){ int n=0; for(int xi=-3;xi<=3;xi++) for(int zi=0;zi<3;zi++) for(int vi=0;vi<3;vi++)
  n+=land(xi*50.0, 1000+zi*400, -60-vi*20); return n; }
int main(){ srand(7); double best[6]; int bs=-1; double lo[6]={0.5,1,3,1.0,0.5,1.0}, hi[6]={8,8,9,1.5,4,3};
 for(int it=0;it<4000;it++){ double cand[6]; for(int j=0;j<6;j++) cand[j]=lo[j]+(hi[j]-lo[j])*R();
   if(it>1500&&bs>0) for(int j=0;j<6;j++){ cand[j]=best[j]*(0.9+0.2*R()); }
   for(int j=0;j<6;j++) bk_p[j]=cand[j]; int s=score(); if(s>bs){bs=s; for(int j=0;j<6;j++)best[j]=cand[j]; fprintf(stderr,"it %d score %d/63\n",it,s);} }
 printf("best %d/63: {",bs); for(int j=0;j<6;j++) printf("%.3f%s",best[j],j<5?", ":""); printf("}\n"); }
