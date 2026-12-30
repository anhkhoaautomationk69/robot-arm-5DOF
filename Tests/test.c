#include <stdio.h>
#include <assert.h>
#define ROBOT_HOST_TEST
#include "robot_kin.c"
#include "robot_app.c"
static unsigned ms, ticks;
void hw_init(void){} void hw_poll(void){} void hw_led(uint8_t x){}
uint8_t hw_key(void){return 0;} int hw_getc(void){return -1;}
void hw_delay(uint32_t x){ms+=x;} uint32_t hw_millis(void){return ms;}
void hw_servo_us(uint8_t k,uint16_t x){assert(!x||(x>=500&&x<=2500));}
uint8_t hw_store_save(const void*p,uint32_t n){return 1;}
uint8_t hw_store_load(void*p,uint32_t n){return 0;}
uint32_t hw_flash_info(uint32_t *p){*p=0;return 512;}
void hw_write(const char*s,uint32_t n){fwrite(s,1,n,stdout);}
void robot_test_hook(const float q[5]){assert(!rk_qok(q));ticks++;}
void cmd(const char *s){char buf[128];strcpy(buf,s);handle(buf);}
void finish(void){assert(seg.type!=SEG_NONE);for(int i=0;i<6000&&seg.type;i++){ms+=20;Robot_Loop();}assert(!seg.type&&!progRun&&!testRun);}
static double dhError(float q[],float p[]){
 const double dh[4][4]={{q[0],119.650001,-.000008314,-90},{-114.106992392-q[1],0,110.000650724,0},{-158.417158264-q[2],15.000030895,-.813166066,90},{92.026467921+q[3],178.254832626,0,0}};
 double x=-.0000495,y=.00000549,z=0,d=acos(-1.)/180;
 for(int i=3;i>=0;i--){
  double t=dh[i][0]*d,h=dh[i][3]*d,a=x+dh[i][2],b=cos(h)*y-sin(h)*z;
  z=sin(h)*y+cos(h)*z+dh[i][1];
  x=cos(t)*a-sin(t)*b;y=sin(t)*a+cos(t)*b;
 }
 return hypot(hypot(x-p[0],y-p[1]),z-p[2]);
}
int main(int argc,char **argv){double mx=0;
 setbuf(stdout,NULL);Robot_Init();
 if(argc>1){
   char buf[128];puts("SIM_READY");
   while(fgets(buf,sizeof buf,stdin)){
     buf[strcspn(buf,"\r\n")]=0;cmd(buf);
     if(seg.type)finish();
   }
   return 0;
 }
 cmd("MAP");assert(!attached && !seg.type);cmd("?");
 float p[3],a[4],q[5]={0},worst=0;
 rk_fk(q,0,p);
 assert(fabs(p[0]-133.117189)<0.001&&fabs(p[1]-14.999981)<0.001&&fabs(p[2]-228.719684)<0.001);
 int n=0;
 for(q[0]=-90;q[0]<=90;q[0]+=15)for(q[1]=-80;q[1]<=30;q[1]+=5)
 for(q[2]=-50;q[2]<=60;q[2]+=5)for(q[3]=-90;q[3]<=90;q[3]+=15){
 if(rk_qok(q))continue;
 rk_fk(q,0,p);mx=fmax(mx,dhError(q,p));assert(!rk_ik(p,q[3],56,a));
 for(int k=0;k<4;k++)worst=fmaxf(worst,fabsf(q[k]-a[k]));
 n++;}
 printf("Max DH error %.8f mm\n",mx);assert(mx<0.001); printf("Round trips %d max angle error %.7f deg\n",n,worst);assert(worst<0.01);
 assert(rk_ik((float[]){400,0,0},0,0,a)==RK_E_REACH);
 assert(rk_ik((float[]){NAN,0,0},0,0,a)==RK_E_INVALID);
 assert(rk_ik((float[]){160,0,100},0,57,a)==RK_E_GRIP);
 cmd("EST 160 -60 80 0 185 70 80 0 16");assert(!attached && !seg.type && planTime>0);
 cmd("BOX 150 -70 65 170 -50 95");
 cmd("EST 160 -60 80 0 185 70 80 0 16");assert(planTime==0 && !seg.type);
 cmd("CLR");
 Seg test={0};test.T=.1f;test.type=SEG_JOINT;test.qB[0]=60;
 assert(!checkSeg(&test) && test.T>=1.875f*60/65);
 printf("Minimum time for 60 deg = %.2f s\n",test.T);
 cmd("A");cmd("P");finish();cmd("I");finish();
 cmd("CP 1 0 0 100 -140");cmd("CP 2 640 0 220 -140");cmd("CP 3 640 480 220 20");cmd("CP 4 0 480 100 20");cmd("CH");assert(st.hOk);
 cmd("PX 320 240");
 for(int i=0;i<4;i++){char b[50];sprintf(b,"V %s 320 240",COLOR_NAME[i]);cmd(b);finish();assert(binCount[i]==1);}
 cmd("J 0 0 0 0 0");finish();cmd("G 30");finish();cmd("?");
 printf("PASS ticks=%u\n",ticks);return 0;
}



