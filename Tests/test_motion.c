#include <stdio.h>
#include <assert.h>
#define ROBOT_HOST_TEST
#include "robot_kin.c"
#include "robot_app.c"
static unsigned ms, ticks;
void hw_init(void){} void hw_poll(void){} void hw_led(uint8_t x){}
static uint8_t button; uint8_t hw_key(void){return button;} int hw_getc(void){return -1;}
void hw_delay(uint32_t x){ms+=x;} uint32_t hw_millis(void){return ms;}
void hw_servo_us(uint8_t k,uint16_t x){assert(!x||(x>=500&&x<=2500));}
static Store flash;static int present,fail;uint8_t hw_store_save(const void*p,uint32_t n){if(fail)return 0;memcpy(&flash,p,n);present=1;return 1;}
uint8_t hw_store_load(void*p,uint32_t n){if(!present)return 0;memcpy(p,&flash,n);return 1;}
uint32_t hw_flash_info(uint32_t *p){*p=0;return 512;}
void hw_write(const char*s,uint32_t n){fwrite(s,1,n,stdout);}
void robot_test_hook(const float q[5]){assert(!rk_qok(q));ticks++;}
void cmd(const char *s){char buf[128];strcpy(buf,s);handle(buf);}
void finish(void){assert(seg.type!=SEG_NONE);for(int i=0;i<6000&&seg.type;i++){ms+=20;Robot_Loop();}assert(!seg.type&&!progRun&&!testRun);}

static void boot(void){ms=0;button=keyPrev=0;lastKey=0;detachAll();Robot_Init();}
int main(void){
 boot();
 assert(pathScale((float[5]){0})>0.99f);
 assert(pathScale((float[5]){-77.5934f,22.68566f,37.717824f,-58.87927f,0})==0);
 float far=pathScale((float[5]){0,-30,20,0,0});
 assert(far>0 && far<1);
 Seg move={.type=SEG_JOINT,.T=.3f,.qB={2}};
 assert(!checkSeg(&move)&&move.T>=cbrtf(.12f)&&move.T<.53f);
 float q[5]; move.type=SEG_BLEND;
 assert(!evalSeg(&move,0,q)&&q[2]==0);
 assert(!evalSeg(&move,.5f,q)&&q[2]>0&&q[0]==1);
 assert(!evalSeg(&move,1,q)&&q[2]==0&&q[0]==2);
 move.qB[0]=0; assert(!evalSeg(&move,.5f,q)&&q[2]==0);
 single=(Task){{160,-60,80},0,{185,70,80},0,16};progMode=1;
 uint8_t a,b;assert(!checkProgram(&a,&b)&&planTime>0);
 obstacles[0]=(KeepOut){{150,-70,65},{170,-50,95}};obstacleCount=1;
 assert(checkProgram(&a,&b)==12 && planTime==0);
 obstacleCount=0;progMode=0;
 ms=3500;Robot_Loop();assert(!attached && !homePending);
 cmd("CAD SAVE -1");assert(!present);
 cmd("W");boot();assert(!homePending);cmd("A");cmd("U 2 1510");cmd("U 3 1490");
 cmd("CAD SAVE -1");assert(validHome(&flash)&&st.dir[4]==-1&&st.center[1]==1510&&st.center[2]==1490);
 cmd("CAD");boot();ms=2999;Robot_Loop();assert(!attached&&homePending);
 ms=3000;Robot_Loop();assert(attached&&!homePending&&usOut[1]==1510&&usOut[2]==1490);
 assert(toMicros(4,5)<1500);cmd("RDY");
 boot();cmd("S");ms=4000;Robot_Loop();assert(!attached&&!homePending);
 boot();button=1;ms=3100;Robot_Loop();assert(!attached&&!homePending);
 boot();cmd("CAD OFF");boot();assert(!homePending);
 cmd("A");fail=1;cmd("CAD SAVE");assert(!validHome(&st));fail=0;
 cmd("CAD SAVE");cmd("E 2 1");boot();assert(!homePending);
 flash.homeTag=HOME_TAG;flash.center[0]=NAN;boot();assert(!homePending);
 puts("PASS CAD HOME");return 0;
}
