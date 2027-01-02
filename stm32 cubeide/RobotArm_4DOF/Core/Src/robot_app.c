/* Full Robot - 5 Servos. Joint commands are offsets from Isometric Home.
 *  - Quy dao: noi suy QUINTIC tung khop (doan di chuyen tu do) va QUINTIC theo DUONG THANG cua TCP
 *    (IK moi chu ky 20 ms) cho doan ha / nhac / khep / mo - giong robot_arm_pick_place_demo.m.
 *  - Vision STEP9: JOB, HB, ACK step ticket, FLT, RST CLEAR.
 *  - Hieu chuan servo tu dong theo bang DH / CAD: Z (lap tay don o home), I (kiem tra chieu), Y, E.
 *
 * GIAO TIEP: cong COM ao (USB-C BlackPill), moi lenh 1 dong ket thuc bang '\n'.
 *    M                          danh sach lenh
 *    A / D                      bat / tha servo
 *    H [T]                      ve home trong T giay (mac dinh 2)
 *    J q1 q2 q3 q4 g [T]        di den goc khop (deg), noi suy quintic
 *    X x y z psi g [T]          di den diem TCP (mm, khung {0}) bang IK atan2
 *    L x y z psi g [T]          di THANG den diem TCP (IK moi chu ky)
 *    G g [T]                    chi khep / mo tay gap (TCP dung yen)
 *    JOB px py pz psP lx ly lz psL gc   one supervised task
 *    S                          dung khan cap      ?  trang thai
 *    F f                        he so thoi gian (2 = cham gap doi)
 *  HIEU CHUAN THEO BANG DH / CAD (khong can do goc):
 *    Z                          lap tay don: 5 servo giu 1500 us = tu the home DH (q = 0, g = 0)
 *    I                          tu kiem tra chieu: tung khop +20 do roi ve home
 *    Y k                        dao chieu khop k (tu luu)      E k d   dich home khop k them d do (tu luu)
 *  THU CONG: U k us (xuat thang xung) | C k center usPerDeg dir | K (xem) | W (luu Flash) | R (mac dinh)
 *  DANH SACH VAT: T k px py pz psP lx ly lz psL gc | N n | Q
 *  CAMERA: CP i u v x y | CH | CV | PX u v | ZP z | ZB | B MAU x y z g [dx dy]
 *  Tra loi: "OK ..." khi nhan lenh, "DONE" khi xong chuyen dong, "ERR ..." khi loi, "STOP ..." khi dung.
 */
#include "robot_app.h"
#include "robot_kin.h"
#include "robot_hw.h"
#include "robot_config.h"
#include <string.h>
#include <stddef.h>
#include <stdlib.h>
#include <ctype.h>
#include <math.h>

#ifdef ROBOT_HOST_TEST                                /* chi dung khi kiem tra tren PC */
void robot_test_hook(const float q[5]);
#define TEST_HOOK(q) robot_test_hook(q)
#else
#define TEST_HOOK(q)
#endif

/* ============================== IN RA ============================== */
static void P(const char *s)  { hw_write(s, (uint32_t)strlen(s)); }
static void PL(const char *s) { P(s); P("\r\n"); }
static void PC(char c)        { hw_write(&c, 1); }
static void PI(long v)
{
  char b[12]; int n = 0; unsigned long u = v < 0 ? (unsigned long)(-v) : (unsigned long)v;
  do { b[n++] = (char)('0' + u % 10u); u /= 10u; } while (u && n < 11);
  if (v < 0) PC('-');
  while (n) PC(b[--n]);
}
static void PF(float v, int d)                       /* in so thuc d chu so thap phan */
{
  long sc = 1; for (int i = 0; i < d; i++) sc *= 10;
  float a = fabsf(v);
  long iv = (long)(a * (float)sc + 0.5f);
  if (v < 0 && iv) PC('-');
  PI(iv / sc);
  if (d) { PC('.'); long f = iv % sc; for (long m = sc / 10; m; m /= 10) { PC((char)('0' + (f / m) % 10)); } }
}

/* ============================== LUU TRU ============================== */
typedef struct { float pick[3]; float psiPick; float place[3]; float psiPlace; float gClose; } Task;
#define MAXT 6
typedef struct {
  uint16_t magic;
  uint16_t homeTag; /* previous alignment padding, zero in legacy defaults */
  float  center[5];     /* xung (us) khi khop o home (q = 0) */
  float  usPerDeg[5];   /* us / do */
  int8_t dir[5];        /* +1 / -1 */
  uint8_t nTasks;
  Task   task[MAXT];
  uint8_t hOk;          /* 1 = da hieu chuan camera */
  float  Hn[8];         /* homography pixel -> mm (chuan hoa u,v / 1000 ; x,y / 100) */
  float  cp[4][4];      /* 4 cap diem: u v (pixel)  x y (mm) */
  float  pickZ;         /* do cao TCP khi gap (mm) */
  float  bin[4][6];     /* o dat moi mau: x y z gKep dx dy */
} Store;
#define MAGIC 0xB51Au /* Do not load calibration or tasks of the previous arm. */
_Static_assert(offsetof(Store, center)==4 && sizeof(Store)==468, "Check Flash layout");
#define HOME_TAG 0xC5A1u
static Store st;
static uint8_t homePending;
static uint32_t homeStart;
static int validHome(const Store *v)
{
  if (v->magic!=MAGIC || v->homeTag!=HOME_TAG) return 0;
  for (int k=0;k<5;k++)
    if (!isfinite(v->center[k]) || v->center[k]<SERVO_US_MIN || v->center[k]>SERVO_US_MAX ||
        !isfinite(v->usPerDeg[k]) || v->usPerDeg[k]<=0 || v->usPerDeg[k]>100 ||
        (v->dir[k]!=1 && v->dir[k]!=-1)) return 0;
  return 1;
}

/* HIEU CHUAN MAC DINH SUY RA TU BANG DH + MO HINH SOLIDWORKS (giong ban Arduino):
 *  center = 1500 us (lap tay don o tu the home DH bang lenh Z), usPerDeg = 2000/180,
 *  Provisional directions assuming increasing pulse is clockwise at the horn.
 * CAD shaft normals: +Z, -Y, -Y, +tool, +tool. Verify on actual motors. */
static const int8_t DIR_CAD[5] = {-1, -1, -1, -1, +1};

static void setDefaults(void)
{
  memset(&st, 0, sizeof st);
  st.magic = MAGIC;
  for (int k = 0; k < 5; k++) { st.center[k] = 1500.0f; st.usPerDeg[k] = 2000.0f / 180.0f; st.dir[k] = DIR_CAD[k]; }
  /* Reachable examples only. Replace with measured workcell points. */
  static const Task def[4] = {
    {{160,-90,85},0,{145,105,90},0,J5_HOLD_DEG},
    {{185,-45,110},30,{110,150,80},-45,J5_HOLD_DEG},
    {{125,-125,90},-30,{185,70,130},60,J5_HOLD_DEG},
    {{205,0,100},45,{75,185,85},0,J5_HOLD_DEG}};
  st.nTasks = 4;
  for (int i = 0; i < 4; i++) st.task[i] = def[i];
  st.hOk = 0; st.pickZ = 80.0f;
  static const float b[4][6] = {{185,70,80,J5_HOLD_DEG,-30,0},{145,105,80,J5_HOLD_DEG,-30,0},
                                {110,150,80,J5_HOLD_DEG,-30,0},{75,185,80,J5_HOLD_DEG,-30,0}};
  memcpy(st.bin, b, sizeof b);
}
static uint8_t saveStore(void) { return hw_store_save(&st, sizeof st); }

/* ============================== LOI ============================== */
static void printErr(uint8_t code)
{
  P("ERR ");
  switch (code) {
    case 1: case 2: case 3: case 4: P("q"); PI(code); PL(" vuot gioi han"); break;
    case 5:  PL("khuyu ngoai mien"); break;
    case 6:  PL("co tay duoi 65 mm hoac TCP duoi mat ban"); break;
    case 7:  PL("g ngoai [-40, 56]"); break;
    case 8:  PL("tham so khong hop le"); break;
    case 9:  PL("xung vuot bien hieu chuan"); break;
    case 10: PL("TCP qua gan truc de"); break;
    case 11: PL("ngoai tam voi"); break;
    case 12: PL("COLLISION"); break;
    case 14: PL("J5 CUBE20 limit 6 deg"); break;
    case 13: PL("NEAR SINGULARITY"); break;
    case 20: PL("servo chua bat (gui A)"); break;
    case 21: PL("dang chuyen dong (gui S de dung)"); break;
    case 22: PL("lenh sai / thieu tham so"); break;
    case 23: PL("mau khong co (RED GREEN BLUE YELLOW)"); break;
    case 24: PL("chua hieu chuan camera (CP x4 roi CH)"); break;
    case 25: PL("IN_BIN vat nam trong o dat"); break;
    case 26: PL("khong ghi duoc Flash"); break;
    default: PI(code); PL("");
  }
}

/* ============================== SERVO ============================== */
static uint8_t attached = 0;
static float   qCur[5] = {0, 0, 0, 0, 0};             /* q1..q4, g (deg, 0 = home) */
static uint16_t usOut[5];

static uint16_t toMicros(int k, float qk)
{
  float us = st.center[k] + (float)st.dir[k] * st.usPerDeg[k] * qk;
  if (us < SERVO_US_MIN) us = SERVO_US_MIN;
  if (us > SERVO_US_MAX) us = SERVO_US_MAX;
  return (uint16_t)(us + 0.5f);
}
static void setUs(int k, uint16_t us) { usOut[k] = us; hw_servo_us((uint8_t)k, us); }
static void writeServos(void)
{
  if (!attached) return;
  for (int k = 0; k < 5; k++) setUs(k, toMicros(k, qCur[k]));
}
static void attachAll(void)                           /* bat lech tung servo -> khong keo dong qua 10 A */
{
  if (attached) { writeServos(); return; }
  attached = 1;
  for (int k = 0; k < 5; k++) {
    setUs(k, toMicros(k, qCur[k]));
    if (k < 4) hw_delay(ROBOT_ATTACH_STAGGER_MS);
  }
}
static void detachAll(void) { for (int k = 0; k < 5; k++) setUs(k, 0); attached = 0; }

/* ============================== QUY DAO QUINTIC ============================== */
enum { SEG_NONE, SEG_JOINT, SEG_LINE, SEG_BLEND };
typedef struct { uint8_t type; float T; float qA[5], qB[5]; float pA[3], pB[3]; float psiA, psiB, gA, gB; } Seg;
static Seg seg;
static uint32_t segT0 = 0, lastTick = 0;
static uint8_t keyPrev = 0;
static float timeScale = 1.0f;

static uint8_t progRun = 0, progMode = 0;              /* 0 = chuong trinh P, 1 = 1 vat (O / V) */
static Task single;
static uint8_t progStep = 0;
static uint8_t testRun = 0, testIdx = 0;

static uint8_t binCount[4] = {0, 0, 0, 0};

static float quintic(float t) { return t * t * t * (10.0f + t * (-15.0f + 6.0f * t)); }

static void lineSeg(Seg *s, const float pA[3], const float pB[3], float psiA, float psiB, float gA, float gB, float T)
{
  s->type = SEG_LINE; s->T = T;
  for (int k = 0; k < 3; k++) { s->pA[k] = pA[k]; s->pB[k] = pB[k]; }
  s->psiA = psiA; s->psiB = psiB; s->gA = gA; s->gB = gB;
}
static void homeSeg(Seg *s, const float qS[5], float T)
{
  s->type = SEG_JOINT; s->T = T;
  for (int k = 0; k < 5; k++) { s->qA[k] = qS[k]; s->qB[k] = 0.0f; }
}

/* doan thu 'step' (0..7) cua vat tk, bat dau tu qS */
static uint8_t makeStep(const Task *tk, uint8_t step, const float qS[5], Seg *s)
{
  float up[3] = {tk->pick[0], tk->pick[1], tk->pick[2] + HAPP};
  float lp[3] = {tk->place[0], tk->place[1], tk->place[2] + HAPP};
  float q[4]; uint8_t e;
  for (int k = 0; k < 5; k++) s->qA[k] = qS[k];
  switch (step) {
    case 0:                                           /* toi tren diem gap (noi suy khop) */
      if ((e = rk_ik(up, tk->psiPick, G_OPEN, q))) return e;
      s->type = SEG_JOINT; s->T = T_MOVE;
      for (int k = 0; k < 4; k++) s->qB[k] = q[k];
      s->qB[4] = G_OPEN; return 0;
    case 1: lineSeg(s, up, tk->pick, tk->psiPick, tk->psiPick, G_OPEN, G_OPEN, T_LINE); return 0;          /* ha */
    case 2: lineSeg(s, tk->pick, tk->pick, tk->psiPick, tk->psiPick, G_OPEN, tk->gClose, T_GRIP); return 0; /* khep */
    case 3: lineSeg(s, tk->pick, up, tk->psiPick, tk->psiPick, tk->gClose, tk->gClose, T_LINE); return 0;   /* nhac */
    case 4:                                           /* chuyen sang tren diem dat */
      if ((e = rk_ik(lp, tk->psiPlace, tk->gClose, q))) return e;
      s->type = SEG_BLEND; s->T = T_TRANSFER;
      for (int k = 0; k < 4; k++) s->qB[k] = q[k];
      s->qB[4] = tk->gClose; return 0;
    case 5: lineSeg(s, lp, tk->place, tk->psiPlace, tk->psiPlace, tk->gClose, tk->gClose, T_LINE); return 0; /* ha */
    case 6: lineSeg(s, tk->place, tk->place, tk->psiPlace, tk->psiPlace, tk->gClose, G_OPEN, T_GRIP); return 0; /* mo */
    case 7: lineSeg(s, tk->place, lp, tk->psiPlace, tk->psiPlace, G_OPEN, G_OPEN, T_LINE); return 0;      /* nhac */
  }
  return 22;
}

/* Conservative segment vs inflated axis-aligned box, all dimensions mm. */
typedef struct { float lo[3], hi[3]; } KeepOut;
static KeepOut obstacles[16];
static unsigned obstacleCount;
static int intersects(const float a[3],const float b[3],float r,const KeepOut *box)
{
  float lo=0, hi=1;
  for(int j=0;j<3;j++){
    float d=b[j]-a[j], x=box->lo[j]-r-a[j], y=box->hi[j]+r-a[j];
    if(fabsf(d)<1e-5f){ if(x>0 || y<0) return 0; continue; }
    x/=d; y/=d;
    lo=fmaxf(lo,fminf(x,y)); hi=fminf(hi,fmaxf(x,y));
    if(lo>hi) return 0;
  }
  return 1;
}
/* Jaw block from CAD: normal +-14.7, tool axis -23.2..+15 from TCP, lateral
 * 22.2 plus rack travel. Inflated 2 mm. Separating-axis test against a box.
 * A capsule is too coarse here: fingers must work 4 mm above the stand. */
#define JAW_MARGIN 2.0f
static int jawHits(const float c[3],float A[3][3],const float h[3],const KeepOut *b)
{
  float e[3],t[3];
  for(int i=0;i<3;i++){e[i]=(b->hi[i]-b->lo[i])/2;t[i]=c[i]-(b->hi[i]+b->lo[i])/2;}
  for(int i=0;i<3;i++)
    if(fabsf(t[i])>e[i]+h[0]*fabsf(A[0][i])+h[1]*fabsf(A[1][i])+h[2]*fabsf(A[2][i])) return 0;
  for(int j=0;j<3;j++)
    if(fabsf(t[0]*A[j][0]+t[1]*A[j][1]+t[2]*A[j][2])>
       h[j]+e[0]*fabsf(A[j][0])+e[1]*fabsf(A[j][1])+e[2]*fabsf(A[j][2])) return 0;
  for(int i=0;i<3;i++) for(int j=0;j<3;j++){
    int i1=(i+1)%3,i2=(i+2)%3,j1=(j+1)%3,j2=(j+2)%3;
    float r=e[i1]*fabsf(A[j][i2])+e[i2]*fabsf(A[j][i1])+h[j1]*fabsf(A[j2][i])+h[j2]*fabsf(A[j1][i]);
    if(fabsf(t[i2]*A[j][i1]-t[i1]*A[j][i2])>r+1e-4f) return 0;
  }
  return 1;
}
static int collision(const float q[5])
{
  const KeepOut base={{-65,-65,0},{65,65,65}};
  float t=q[0]*D2R, c=cosf(t), s=sinf(t), u=(E2H+q[1])*D2R;
  float v=(E3H+q[1]+q[2])*D2R;
  float p[4][3]={{0,0,LD1}};
  float re=LA1+LA2*cosf(u);
  p[1][0]=re*c-LD3*s; p[1][1]=re*s+LD3*c; p[1][2]=LD1+LA2*sinf(u);
  rk_fk(q,q[4],p[3]);
  float axis[3]={c*cosf(v),s*cosf(v),sinf(v)};
  for(int k=0;k<3;k++){
    p[2][k]=p[3][k]-(LD4-WRIST_D)*axis[k];
    p[3][k]+=15*axis[k]; /* include fingertips */
  }
  /* DH frame 4: x = jaw closing direction, z = tool axis */
  float roll=(ROLL_HOME+q[3])*D2R,cr=cosf(roll),sr=sinf(roll);
  float F[3]={sinf(v)*c,sinf(v)*s,-cosf(v)},Y[3]={-s,c,0},A[3][3],jc[3],low;
  for(int k=0;k<3;k++){
    A[0][k]=F[k]*cr+Y[k]*sr; A[1][k]=Y[k]*cr-F[k]*sr; A[2][k]=axis[k];
    jc[k]=p[3][k]-19.1f*axis[k];
  }
  const float half[3]={22.2f+PINION_R*fabsf(q[4])*D2R+JAW_MARGIN,14.7f+JAW_MARGIN,19.1f+JAW_MARGIN};
  low=jc[2]; for(int j=0;j<3;j++) low-=half[j]*fabsf(A[j][2]);
  if(low<=0 || jawHits(jc,A,half,&base)) return 1;
  for(unsigned j=0;j<obstacleCount;j++) if(jawHits(jc,A,half,&obstacles[j])) return 1;
  /* wrist housing ends 24.2 mm behind TCP */
  float hs[3]; for(int k=0;k<3;k++) hs[k]=p[3][k]-39.2f*axis[k];
  const float radius[3]={25,24,30};
  for(int i=0;i<3;i++){
    float r=radius[i]+3;
    const float *end=i==2?hs:p[i+1];
    if(fminf(p[i][2],end[2])<=r) return 1;
    if(i && intersects(p[i],end,r,&base)) return 1;
    for(unsigned j=0;j<obstacleCount;j++)
      if(intersects(p[i],end,r,&obstacles[j])) return 1;
  }
  /* Tool vs upper arm. Bound missed distance between 10 mm samples. */
  for(int j=0;j<=11;j++){
    float d=0,l=0,w[3],a[3];
    for(int k=0;k<3;k++){
      w[k]=p[0][k]+(p[1][k]-p[0][k])*j/11.0f-p[2][k];
      a[k]=p[3][k]-p[2][k]; d+=w[k]*a[k]; l+=a[k]*a[k];
    }
    float h=fminf(1,fmaxf(0,d/l)), dist=0;
    for(int k=0;k<3;k++){float e=w[k]-h*a[k]; dist+=e*e;}
    if(dist<63*63) return 1;
  }
  return 0;
}

/* Translational J1..J3 in a rotating radial frame:
 * [-y -h -z; r 0 0; 0 x w]. 1/(||J||F ||inv(J)||F) <= sigmaMin/sigmaMax.
 * Non-finite, rank deficient and poorly conditioned poses are rejected.
 */
static float pathScale(const float q[5])
{
  float a=(E2H+q[1])*D2R, b=(E3H+q[1]+q[2])*D2R, t=(ROLL_HOME+q[3])*D2R;
  float off=LA3+TCP_X*cosf(t)-TCP_Y*sinf(t);
  float y=LD3+TCP_X*sinf(t)+TCP_Y*cosf(t);
  float z=LD4*sinf(b)-off*cosf(b), w=LD4*cosf(b)+off*sinf(b);
  float h=LA2*sinf(a)+z, x=LA2*cosf(a)+w, r=LA1+x;
  float det2=z*x-h*w;
  float ss=h*h+x*x+z*z+w*w, rr=r*r+y*y;
  float den=sqrtf((ss+rr)*(det2*det2+rr*(x*x+w*w)+r*r*(h*h+z*z)));
  if (!(den>0.0f)) return 0;
  float eta=fabsf(r*det2)/den;
  if (!isfinite(eta) || eta<MOTION_STOP_RCOND) return 0;
  float near=0.35f+0.65f*(eta-MOTION_STOP_RCOND)/(MOTION_SLOW_RCOND-MOTION_STOP_RCOND);
  float reach=fminf(1.f,fmaxf(0.f,(sqrtf(rr)-150.f)/130.f));
  return fminf(near,1.f-0.25f*reach);
}

/* Two linear joint legs meeting above the joint midpoint. Integrate a
 * quintic slope transition over progress [1/4,3/4] for C3 corner blending.
 * Only the elevated transfer is rounded. Pick and release remain exact. */
static float roundCorner(float u)
{
  float s=fminf(u,1.f-u), x=fmaxf(0.f,2.f*s-0.5f);
  return 2.f*s-2.f*x*x*x*x*(2.5f-3.f*x+x*x);
}

static uint8_t evalChecked(const Seg *s, float tau, float q[5], float *scale)
{
  float u = quintic(tau);
  if (s->type == SEG_JOINT || s->type == SEG_BLEND) {
    for (int k = 0; k < 5; k++) q[k] = s->qA[k] + (s->qB[k] - s->qA[k]) * u;
    if (s->type==SEG_BLEND) {
      float lift=fminf(MOTION_VIA_DEG,60.f-fmaxf(s->qA[2],s->qB[2]));
      float span=0.f;
      for(int k=0;k<4;k++) span=fmaxf(span,fabsf(s->qB[k]-s->qA[k]));
      lift=fminf(lift,0.5f*span);
      q[2]+=fmaxf(0.f,lift)*roundCorner(u);
    }
  } else {
    float p[3];
    for (int k = 0; k < 3; k++) p[k] = s->pA[k] + (s->pB[k] - s->pA[k]) * u;
    float g = s->gA + (s->gB - s->gA) * u;
    uint8_t e = rk_ik(p, s->psiA + (s->psiB - s->psiA) * u, g, q);
    if (e) return e;
    q[4] = g;
  }
  /* Enforce on all planned motion, including legacy tasks from Flash. */
  if (q[4]>J5_CUBE_LIMIT_DEG+1e-5f) return 14;
  uint8_t status = rk_qok(q);
  if (status) return status;
  if (collision(q)) return 12;
  float speed=pathScale(q);
  if (!(speed>0)) return 13;
  if (scale) *scale=fminf(*scale,speed);
  for (int k=0; k<5; ++k) {
    float us=st.center[k]+st.dir[k]*st.usPerDeg[k]*q[k];
    if (!isfinite(us) || us<SERVO_US_MIN-0.01f || us>SERVO_US_MAX+0.01f) return RK_E_PWM;
  }
  return RK_OK;
}
static uint8_t evalSeg(const Seg *s,float tau,float q[5])
{
  return evalChecked(s,tau,q,NULL);
}
/* Quintic extrema and finite differences of the actual IK path in normalized time. */
static float planTime;
static float durations[MAXT*8+1];
static uint8_t checkSeg(Seg *s)
{
  const float vmax[5]={65,45,50,75,65}, amax[5]={130,90,100,150,130};
  const float jmax[5]=MOTION_JERK_LIMITS;
  float ddq[5]={0}, jerkTime3=0.f, scale=1.f;
  enum { N=48 };
  float q[5],prev[5]={0},dq[5]={0},first[5]={0};
  if(!isfinite(s->T) || s->T<=0 || s->T>600) return RK_E_INVALID;
  float t=0.36f;
  for(int i=0;i<=N;i++){
    uint8_t e=evalChecked(s,(float)i/N,q,&scale);
    if(e) return e;
    for(int k=0;k<5;k++){
      if(!i) first[k]=q[k];
      float v=(q[k]-prev[k])*N;
      if(i && s->type!=SEG_JOINT){
        float a=(v-dq[k])*N;
        if(i>2) jerkTime3=fmaxf(jerkTime3,1.25f*fabsf(a-ddq[k])*N/jmax[k]);
        ddq[k]=a;
        t=fmaxf(t,1.10f*fabsf(v)/vmax[k]);
        if(i>1) t=fmaxf(t,sqrtf(1.15f*fabsf(v-dq[k])*N/amax[k]));
      }
      if(i==N){
        float delta=fabsf(q[k]-first[k]);
        jerkTime3=fmaxf(jerkTime3,60.f*delta/jmax[k]);
        t=fmaxf(t,1.875f*delta/vmax[k]);
        t=fmaxf(t,sqrtf(5.773503f*delta/amax[k]));
      }
      prev[k]=q[k];dq[k]=v;
    }
  }
  float step=ROBOT_TICK_MS/1000.0f;
  t=fmaxf(t,cbrtf(jerkTime3));
  s->T=ceilf(fmaxf(t,s->T)*timeScale/(step*scale))*step;
  if (!isfinite(s->T) || s->T>600.f) return RK_E_INVALID;
  return RK_OK;
}
static uint8_t nTaskRun(void)    { return progMode ? 1 : st.nTasks; }

static uint8_t checkProgram(uint8_t *badTask, uint8_t *badStep)   /* kiem tra TOAN BO truoc khi chay */
{
  float qS[5]; memcpy(qS, qCur, sizeof qS);
  Seg s; float total=0; planTime=0;
  for (uint8_t t = 0; t < nTaskRun(); t++) {
    const Task *tk = progMode ? &single : &st.task[t];
    if (tk->gClose>J5_CUBE_LIMIT_DEG) {
      *badTask=t+1; *badStep=3; return 14;
    }
    for (uint8_t i = 0; i < 8; i++) {
      *badTask = (uint8_t)(t + 1); *badStep = (uint8_t)(i + 1);
      uint8_t e = makeStep(tk, i, qS, &s); if (e) return e;
      e = checkSeg(&s); if (e) return e;
      durations[8*t+i]=s.T; total+=s.T;
      evalSeg(&s, 1.0f, qS);
    }
  }
  homeSeg(&s, qS, T_MOVE); *badStep = 9;
  uint8_t err=checkSeg(&s);
  if(!err){durations[8*nTaskRun()]=s.T; planTime=total+s.T;}
  return err;
}

static void startSeg(const Seg *s) { seg = *s; segT0 = hw_millis(); }  /* dung luoi 20 ms */

static void stopAll(const char *why)
{
  seg.type = SEG_NONE; progRun = 0; testRun = 0;
  P("STOP "); PL(why);
}


/* A commanded endpoint is not evidence of physical completion. Each step
 * holds its last PWM until the operator confirms that specific endpoint. */
enum { IDLE9, MOVING9, WAIT9, LOCK9, RESET9 };
static uint8_t guard, step9;
static uint32_t beat9, wait9, ticket9;
static float safeZ;          /* lift height of the running job, 0 = none */
static uint8_t resetPhase;   /* 0 lift, 1 arm Home with jaws held, 2 jaws to Home */
static void fault9(const char *why)
{
  guard=LOCK9;homePending=0;
  stopAll(why);
}
static int armHome9(void)   /* J1..J4 only, jaws may still hold the part */
{
  for(int i=0;i<4;i++)
    if (!isfinite(qCur[i]) || fabsf(qCur[i])>.001f || usOut[i]!=toMicros(i,0)) return 0;
  return attached && validHome(&st);
}
static int atHome9(void)
{
  if (!attached || !validHome(&st)) return 0;
  for(int i=0;i<5;i++)
    if (!isfinite(qCur[i]) || fabsf(qCur[i])>.001f || usOut[i]!=toMicros(i,0)) return 0;
  return 1;
}
static void watch9(void)
{
  uint32_t now=hw_millis();
  if (guard==IDLE9 || guard==LOCK9) return;
  if (now-beat9>900u) fault9("LOCK link timeout");
  else if (guard==WAIT9 && now-wait9>30000u) fault9("LOCK confirmation timeout");
}
static void arrived9(void)
{
  for(int k=0;k<5;k++) {
    if (usOut[k]!=toMicros(k,qCur[k])) {fault9("LOCK PWM mismatch");return;}
  }
  if (step9==0 ? !armHome9() : step9==9 && !atHome9()) {fault9("LOCK home");return;}
  seg.type=SEG_NONE;guard=WAIT9;wait9=hw_millis();
  ticket9=ticket9%999999u+1;
  P("WAIT ");PI(step9);PC(' ');PI(ticket9);PL("");
}
/* Recovery never releases the part on the way. Straight up first, then J1..J4
 * Home with the commanded jaw angle kept. Jaws move only after ACK 0. */
static uint8_t resetMove(uint8_t phase)
{
  Seg s={0};
  float p[3]; rk_fk(qCur,qCur[4],p);
  if (phase==0 && p[2]>=safeZ-1.0f) phase=1;
  if (phase==0) {
    float up[3]={p[0],p[1],safeZ};
    lineSeg(&s,p,up,qCur[3],qCur[3],qCur[4],qCur[4],1.0f);
  } else {
    homeSeg(&s,qCur,phase==1?2.0f:1.0f);
    if (phase==1) s.qB[4]=qCur[4];
  }
  if (checkSeg(&s)) return 0;
  resetPhase=phase;step9=0;guard=RESET9;beat9=hw_millis();startSeg(&s);
  return 1;
}
static void advance9(void)
{
  if (step9==0) { if (!resetMove(2)) fault9("LOCK jaw path"); return; }
  if (step9==9) { guard=IDLE9;progRun=0;safeZ=0;PL("DONE");return; }
  Seg next={0};
  progStep=step9++;
  if (step9==9) homeSeg(&next,qCur,T_MOVE);
  else if (makeStep(&single,progStep,qCur,&next)) {fault9("LOCK IK");return;}
  /* Recheck from actual last command, never from a skipped waypoint. */
  if(checkSeg(&next)) {fault9("LOCK path");return;}
  guard=MOVING9;beat9=hw_millis();startSeg(&next);
}

/* ---- lenh I: kiem tra chieu tung khop ---- */
static void printTestMsg(int k)
{
  switch (k) {
    case 0: PL("KHOP 1 (de, M1) +20 do: tay gap phai quay sang TRAI robot (nguoc kim dong ho nhin tu tren)"); break;
    case 1: PL("KHOP 2 (vai, M2) +20 do: goc canh tay tren TANG tu 114 do (khuyu lui va ha)"); break;
    case 2: PL("KHOP 3 (khuyu, M3) +20 do: cang tay NANG tuong doi voi canh tay tren"); break;
    case 3: PL("KHOP 4 (co tay, M4) +20 do: tay gap xoay THEO kim dong ho khi nhin tu co tay ra dau ngon"); break;
    default: PL("KHOP 5 (kep, M5) +6 do: hai ngon phai KHEP LAI"); break;
  }
}
static uint8_t testNext(void)
{
  if (testIdx > 10) return 0;
  Seg s; memset(&s, 0, sizeof s);
  s.type = SEG_JOINT; s.T = (testIdx == 0) ? 2.0f : 1.5f;
  for (int j = 0; j < 5; j++) { s.qA[j] = qCur[j]; s.qB[j] = 0.0f; }
  if (testIdx > 0 && (testIdx % 2) == 1) { int k = (testIdx - 1) / 2; s.qB[k] = k==4 ? J5_CUBE_LIMIT_DEG : 20.0f; printTestMsg(k); }
  uint8_t e = checkSeg(&s);
  if (e) { printErr(e); return 0; }
  startSeg(&s); testIdx++;
  return 1;
}

/* goi moi 20 ms */
static void tick(void)
{
  if (seg.type == SEG_NONE) return;
  float tau = (float)(hw_millis() - segT0) / (seg.T * 1000.0f);
  if (tau > 1.0f) tau = 1.0f;
  float q[5];
  uint8_t e = evalSeg(&seg, tau, q);
  if (e) { printErr(e); if(guard!=IDLE9) fault9("LOCK path"); else stopAll("loi quy dao"); return; }
  memcpy(qCur, q, sizeof q);
  writeServos();
  TEST_HOOK(qCur);
  if (tau < 1.0f) return;
  /* het doan */
  if (testRun) {
    if (!testNext()) {
      testRun = 0; seg.type = SEG_NONE;
      PL("Xong kiem tra. Khop nao quay NGUOC mo ta -> gui Y k (k = so khop). Lech home vai do -> E k d.");
      PL("DONE");
    }
    return;
  }
  if (guard==RESET9 && resetPhase==0) {
    if (!resetMove(1)) fault9("LOCK unsafe Home path");
    return;
  }
  if (guard==RESET9 && resetPhase==2) {
    seg.type=SEG_NONE;
    if (!atHome9()) {fault9("LOCK home");return;}
    guard=IDLE9;progRun=0;safeZ=0;PL("RESET DONE");return;
  }
  if (guard==MOVING9 || guard==RESET9) {arrived9();return;}
  seg.type=SEG_NONE;PL("DONE");
}

static void startJob9(void)
{
  if (!atHome9() || single.gClose<=0 || single.gClose>J5_CUBE_LIMIT_DEG) {
    fault9("LOCK check CAD home and grip");return;
  }
  progMode=1;progStep=0;
  uint8_t bt=0,bs=0;
  uint8_t e=checkProgram(&bt,&bs);
  Seg first={0};
  if(e || makeStep(&single,0,qCur,&first)) {
    P("REJECT ");PI(e);PC(' ');PI(bs);PL("");fault9("LOCK preflight");return;
  }
  first.T=durations[0];step9=1;progRun=1;
  safeZ=fmaxf(single.pick[2],single.place[2])+HAPP;
  guard=MOVING9;beat9=hw_millis();startSeg(&first);
}

static void runSingle(Seg *s)                         /* 1 doan don (J X L G H) */
{
  if (!attached) { printErr(20); return; }
  if (seg.type != SEG_NONE) { printErr(21); return; }
  uint8_t e = checkSeg(s);
  if (e) { printErr(e); return; }
  progRun = 0; PL("OK"); startSeg(s);
}

/* ============================== CAMERA ============================== */
static const char *const COLOR_NAME[4] = {"RED", "GREEN", "BLUE", "YELLOW"};

static int colorIndex(const char *t)
{
  for (int i = 0; i < 4; i++) {
    const char *a = COLOR_NAME[i], *b = t; int same = 1;
    while (*a || *b) { if (toupper((unsigned char)*a) != toupper((unsigned char)*b)) { same = 0; break; } a++; b++; }
    if (same) return i;
  }
  return -1;
}

static uint8_t solveH(void)                           /* homography tu 4 cap diem (DLT 8x8, Gauss chon tru) */
{
  float A[8][9];
  for (int i = 0; i < 4; i++) {
    float u = st.cp[i][0] / 1000.0f, v = st.cp[i][1] / 1000.0f, x = st.cp[i][2] / 100.0f, y = st.cp[i][3] / 100.0f;
    float r1[9] = {u, v, 1, 0, 0, 0, -u * x, -v * x, x};
    float r2[9] = {0, 0, 0, u, v, 1, -u * y, -v * y, y};
    for (int j = 0; j < 9; j++) { A[2 * i][j] = r1[j]; A[2 * i + 1][j] = r2[j]; }
  }
  for (int c = 0; c < 8; c++) {
    int piv = c;
    for (int r = c + 1; r < 8; r++) if (fabsf(A[r][c]) > fabsf(A[piv][c])) piv = r;
    if (fabsf(A[piv][c]) < 1e-7f) return 0;
    if (piv != c) for (int j = 0; j < 9; j++) { float t = A[c][j]; A[c][j] = A[piv][j]; A[piv][j] = t; }
    for (int r = 0; r < 8; r++) {
      if (r == c) continue;
      float f = A[r][c] / A[c][c];
      for (int j = c; j < 9; j++) A[r][j] -= f * A[c][j];
    }
  }
  for (int i = 0; i < 8; i++) st.Hn[i] = A[i][8] / A[i][i];
  return 1;
}

static void pxToMm(float u, float v, float *x, float *y)
{
  const float *h = st.Hn; u /= 1000.0f; v /= 1000.0f;
  float w = h[6] * u + h[7] * v + 1.0f;
  *x = 100.0f * (h[0] * u + h[1] * v + h[2]) / w;
  *y = 100.0f * (h[3] * u + h[4] * v + h[5]) / w;
}

static void printCam(void)
{
  P("Camera: "); PL(st.hOk ? "DA hieu chuan" : "CHUA hieu chuan (CP x4 roi CH)");
  for (int i = 0; i < 4; i++) {
    P("CP "); PI(i + 1);
    for (int j = 0; j < 4; j++) { PC(' '); PF(st.cp[i][j], 1); }
    PL("");
  }
  P("ZP "); PF(st.pickZ, 1); PL("");
  for (int i = 0; i < 4; i++) {
    P("B "); P(COLOR_NAME[i]);
    for (int j = 0; j < 6; j++) { PC(' '); PF(st.bin[i][j], 1); }
    P("  da dat "); PI(binCount[i]); PL("");
  }
}

/* ============================== LENH ============================== */
static char  lineBuf[128]; static uint16_t lineLen = 0; static uint8_t overflow = 0;
static float arg[12]; static uint8_t nArg = 0;

static uint8_t parseArgs(char *s)
{
  nArg = 0;
  char *tk = strtok(s, " ,\t");
  while (tk && nArg < 12) {
    char *end;
    float v = strtof(tk, &end);
    if (*end || !isfinite(v) || fabsf(v)>1000000.0f) { nArg=0; return 0; }
    arg[nArg++] = v;
    tk = strtok(NULL, " ,\t");
  }
  return tk == NULL;
}

static void printQ(void)
{
  float p[3]; rk_fk(qCur, qCur[4], p);
  P("q = "); for (int k = 0; k < 4; k++) { PF(qCur[k], 2); PC(' '); }
  P("| g = "); PF(qCur[4], 1);
  P(" | TCP = "); for (int k = 0; k < 3; k++) { PF(p[k], 1); PC(' '); }
  P("| gap mm = "); PF(rk_gap(qCur[4]),2); PC(32);
  P("| servo "); P(attached ? "BAT" : "TAT");
  PL(seg.type == SEG_NONE ? " | dung" : " | dang chay");
}

static void printTask(int i)
{
  const Task *t = &st.task[i];
  P("T "); PI(i + 1);
  for (int k = 0; k < 3; k++) { PC(' '); PF(t->pick[k], 1); }
  PC(' '); PF(t->psiPick, 1);
  for (int k = 0; k < 3; k++) { PC(' '); PF(t->place[k], 1); }
  PC(' '); PF(t->psiPlace, 1); PC(' '); PF(t->gClose, 1); PL("");
}

static void printMap(void)
{
  PL("V2.3 J1=POWER ONLY | J2 groups: S +5V GND | 50 Hz");
  #define MAP_ROW(j,label,pad,pin,timer,ch) \
    PL("Joint " #j " M" #j " " label " J2." #pad " PB" #pin " TIM" #timer "_CH" #ch);
  ROBOT_SERVO_MAP(MAP_ROW)
  #undef MAP_ROW
}

static void printHelp(void)
{
  PL("STEP9: RDY EST BOX CLR JOB HB ACK FLT S ? | LOCK: RST CLEAR | D 5 jaw off | D all off");
  PL("Manual: A D H J X L G I F MAP K | CAD SAVE after physical alignment");
  PL("Each WAIT needs operator confirmation. P/V/O disabled. KEY stops only.");
}

static void handleCam(const char *w, char *rest)      /* V, B, CP, CH, CV, PX, ZP, ZB */
{
  if (!strcmp(w, "V") || !strcmp(w, "B")) {
    char *col = strtok(rest, " ,\t");
    if (!col) { printErr(22); return; }
    char *r = strtok(NULL, "");
    char empty[1] = {0};
    if (!parseArgs(r ? r : empty)) { printErr(22); return; }
    if (w[0] == 'V') {
      if (nArg < 2) { printErr(22); return; }
      if (!attached) { printErr(20); return; }
      PL("ERR use supervised JOB");
    } else {
      int ci = colorIndex(col);
      if (ci < 0 || nArg < 4) { printErr(ci < 0 ? 23 : 22); return; }
      for (int j = 0; j < 6 && j < nArg; j++) st.bin[ci][j] = arg[j];
      PL("OK (gui W de luu)");
    }
    return;
  }
  if (!parseArgs(rest)) { printErr(22); return; }
  if (!strcmp(w, "CP")) {
    if (nArg < 5 || arg[0] < 1 || arg[0] > 4) { printErr(22); return; }
    st.hOk = 0;
    for (int j = 0; j < 4; j++) st.cp[(int)arg[0] - 1][j] = arg[1 + j];
    PL("OK");
  } else if (!strcmp(w, "CH")) {
    if (!solveH()) { st.hOk = 0; PL("ERR 4 diem bi thang hang / trung nhau"); return; }
    st.hOk = 1;
    float e = 0;
    for (int i = 0; i < 4; i++) {
      float x, y; pxToMm(st.cp[i][0], st.cp[i][1], &x, &y);
      float d = hypotf(x - st.cp[i][2], y - st.cp[i][3]);
      if (!isfinite(d) || d>1.0f) { st.hOk=0; printErr(24); return; }
      if (d > e) e = d;
    }
    P("OK homography, sai so tai 4 diem: "); PF(e, 3); PL(" mm (gui W de luu)");
  } else if (!strcmp(w, "CV")) {
    printCam();
  } else if (!strcmp(w, "PX")) {
    if (nArg < 2 || !st.hOk) { printErr(st.hOk ? 22 : 24); return; }
    float x, y; pxToMm(arg[0], arg[1], &x, &y);
    if (!isfinite(x) || !isfinite(y) || hypotf(x,y)>300) { printErr(11); return; }
    float p[3] = {x, y, st.pickZ}, q[4];
    uint8_t e = rk_ik(p, 0, 0, q);
    P("PX -> x = "); PF(x, 1); P(" y = "); PF(y, 1);
    PL(e ? " (robot KHONG voi toi)" : " (robot voi toi)");
  } else if (!strcmp(w, "ZP")) {
    if (nArg >= 1) st.pickZ = arg[0];
    P("OK ZP = "); PF(st.pickZ, 1); PL("");
  } else if (!strcmp(w, "ZB")) {
    memset(binCount, 0, sizeof binCount);
    PL("OK xoa dem o dat");
  } else printErr(22);
}

/* Save actual commanded PWM, never infer horn angles from DH offsets.
 * CAD SAVE -1 explicitly selects decreasing PWM for closing on this build.
 * The operator must first align all axes, including the 20.4 mm jaw gap.
 */
static uint8_t commitHome(const Store *candidate)
{
  static Store verify;
  if (!hw_store_save(candidate,sizeof *candidate) ||
      !hw_store_load(&verify,sizeof verify) ||
      memcmp(candidate,&verify,sizeof verify)!=0) return 0;
  st=verify;
  return 1;
}

static void cadCommand(char *rest)
{
  static Store next;
  while (*rest==' ') ++rest;
  for (char *s=rest; *s; ++s) *s=(char)toupper((unsigned char)*s);
  if (!*rest) {
    P("CAD AUTO "); P(validHome(&st)?"ON":"OFF");
    P(homePending?" WAIT":" IDLE"); P(" | PWM");
    for (int k=0;k<5;k++) {PC(' ');PI(usOut[k]);}
    PL("");return;
  }
  if (!strcmp(rest,"OFF")) {
    homePending=0;
    if (hw_store_load(&next,sizeof next) && next.magic==MAGIC && next.homeTag==HOME_TAG) {
      next.homeTag=0;
      if (!commitHome(&next)) {printErr(26);return;}
    }
    st.homeTag=0;
    PL("OK CAD AUTO OFF (PWM unchanged)");return;
  }
  if (strcmp(rest,"SAVE") && strcmp(rest,"SAVE -1") && strcmp(rest,"SAVE +1")) {
    printErr(22);return;
  }
  if (homePending || !attached || progRun || testRun) {PL("ERR CAD needs A and idle");return;}
  next=st;
  for (int k=0;k<5;k++) next.center[k]=(float)usOut[k];
  if (rest[4]) next.dir[4]=rest[5]=='-'?-1:1;
  next.homeTag=HOME_TAG;
  if (!validHome(&next)) {PL("ERR CAD invalid calibration");return;}
  if (!commitHome(&next)) {printErr(26);return;}
  memset(qCur,0,sizeof qCur);
  PL("OK CAD HOME SAVED | AUTO ON | q=0 | PWM unchanged");
}

static void handle(char *line)
{
  while (*line == ' ') line++;
  if (!line[0]) return;
  if (line[0] == '?') { printQ(); return; }
  char word[4] = {0}; int n = 0;
  while (line[n] && line[n] != ' ' && line[n] != ',' && n < 3) { word[n] = (char)toupper((unsigned char)line[n]); n++; }
  char *rest = line + n;
  watch9();
  if (!strcmp(line,"FLT")) {fault9("LOCK host");return;}
  if (guard==LOCK9) {
    if (!strcmp(line,"RST CLEAR") && attached && validHome(&st)) {
      if (!resetMove(0)) PL("STOP LOCK unsafe Home path");
      return;
    }
    if (!strcmp(line,"D 5")) {setUs(4,0);PL("LOCK J5 OFF");return;}   /* stalled jaw, part may fall */
    if (!strcmp(line,"D")) {detachAll();PL("LOCK SERVO OFF - power cycle to restart");return;} /* arm drops */
    if (strcmp(line,"HB")) PL("STOP LOCK inspect before RST CLEAR");
    return;
  }
  if (guard!=IDLE9) {
    if (!strcmp(line,"HB")) {beat9=hw_millis();return;}
    if (guard==WAIT9 && !strcmp(word,"ACK") && parseArgs(rest) && nArg==2 &&
        arg[0]==step9 && arg[1]==ticket9 && hw_millis()-wait9>=300u) {
      advance9();return;
    }
    fault9("LOCK stopped or invalid sequence");return;
  }
  if (!strcmp(line,"HB")) return;
  if (!strcmp(word,"ACK")) {fault9("LOCK stale ACK");return;}

  if (seg.type!=SEG_NONE && strcmp(word,"S") && strcmp(word,"D") &&
      strcmp(word,"MAP") && strcmp(word,"M") && strcmp(word,"K")) {printErr(21);return;}
  if (!strcmp(word,"CAD")) {cadCommand(rest);return;}
  if (homePending && strcmp(word,"M") && strcmp(word,"MAP") && strcmp(word,"K")) {
    homePending=0;
    if (strcmp(word,"D") && strcmp(word,"S")) {PL("STOP CAD AUTO cancelled; resend command");return;}
  }
  if (!strcmp(word,"RDY") && !*rest) {
    if(!atHome9()) {PL("ERR confirm CAD Home and PWM");return;}
    PL("READY STEP9");return;
  }
  if (!strcmp(word,"JOB")) {
    if(!parseArgs(rest) || nArg!=9){fault9("LOCK invalid job");return;}
    single=(Task){{arg[0],arg[1],arg[2]},arg[3],{arg[4],arg[5],arg[6]},arg[7],arg[8]};
    startJob9();return;
  }
  if (!strcmp(word,"CLR") && !*rest) {obstacleCount=0;PL("CLEARED");return;}
  if (!strcmp(word,"BOX")) {
    if (!parseArgs(rest) || nArg!=6 || obstacleCount>=16) {printErr(22);return;}
    KeepOut box;
    for(int k=0;k<3;k++){
      if(arg[k]>=arg[k+3]){printErr(22);return;}
      box.lo[k]=arg[k];box.hi[k]=arg[k+3];
    }
    obstacles[obstacleCount++]=box;PL("BOXED");return;
  }
  if (!strcmp(word,"EST")) {
    if(!parseArgs(rest)||nArg!=9){printErr(22);return;}
    Task candidate={{arg[0],arg[1],arg[2]},arg[3],{arg[4],arg[5],arg[6]},arg[7],arg[8]};
    single=candidate;progMode=1;
    uint8_t bt=0,bs=0,err=checkProgram(&bt,&bs);
    if(err){P("REJECT ");PI(err);PC(' ');PI(bs);PL("");return;}
    P("COST ");PF(planTime,3);PL("");return;
  }
  if (!strcmp(word, "MAP") && (!*rest || *rest == ' ')) { printMap(); return; }
  if (n == 2 || n == 3 || word[0] == 'V' || word[0] == 'B') { handleCam(word, rest); return; }
  char c = word[0];
  if (!parseArgs(rest)) { printErr(22); return; }
  Seg s; memset(&s, 0, sizeof s);
  float q[4]; uint8_t e;
  switch (c) {
    case 'M': printHelp(); break;
    case 'A': attachAll(); PL("OK servo BAT"); break;
    case 'D': stopAll(""); detachAll(); PL("OK servo TAT"); break;
    case 'S': stopAll("theo lenh"); break;
    case 'H': homeSeg(&s, qCur, nArg >= 1 ? arg[0] : T_MOVE); runSingle(&s); break;
    case 'J':
      if (nArg < 5) { printErr(22); break; }
      s.type = SEG_JOINT; s.T = nArg >= 6 ? arg[5] : T_MOVE;
      for (int k = 0; k < 5; k++) { s.qA[k] = qCur[k]; s.qB[k] = arg[k]; }
      runSingle(&s); break;
    case 'X':
      if (nArg < 5) { printErr(22); break; }
      if ((e = rk_ik(arg, arg[3], arg[4], q))) { printErr(e); break; }
      s.type = SEG_JOINT; s.T = nArg >= 6 ? arg[5] : T_MOVE;
      for (int k = 0; k < 4; k++) { s.qA[k] = qCur[k]; s.qB[k] = q[k]; }
      s.qA[4] = qCur[4]; s.qB[4] = arg[4];
      runSingle(&s); break;
    case 'L': {
      if (nArg < 5) { printErr(22); break; }
      float p0[3]; rk_fk(qCur, qCur[4], p0);
      lineSeg(&s, p0, arg, qCur[3], arg[3], qCur[4], arg[4], nArg >= 6 ? arg[5] : T_LINE);
      runSingle(&s); break; }
    case 'G': {
      if (nArg < 1) { printErr(22); break; }
      /* Symmetric racks: no need to solve IK or move any arm joint. */
      s.type = SEG_JOINT; s.T = nArg >= 2 ? arg[1] : T_GRIP;
      for (int k=0; k<5; ++k) s.qA[k]=s.qB[k]=qCur[k];
      s.qB[4]=arg[0];
      runSingle(&s); break; }
    case 'O': case 'P': PL("ERR use supervised JOB");break;
    case 'F':
      if(nArg && (arg[0]<1 || arg[0]>10)){printErr(22);break;}
      if(nArg) { timeScale = arg[0]; }
      P("OK F = "); PF(timeScale, 2); PL(""); break;
    case 'U': {
      if (nArg < 2 || arg[0] < 1 || arg[0] > 5) { printErr(22); break; }
      int k = (int)arg[0] - 1; int us = (int)arg[1];
      if (us < SERVO_US_MIN) us = SERVO_US_MIN;
      if (us > SERVO_US_MAX) us = SERVO_US_MAX;
      /* Raw J5 calibration remains available before confirming CAD Home. */
      if (k==4 && validHome(&st) &&
          st.dir[4]*(us-(int)toMicros(4,J5_CUBE_LIMIT_DEG))>0) {printErr(14);break;}
      stopAll("hieu chuan");
      setUs(k, (uint16_t)us);
      P("OK servo "); PI(k + 1); P(" = "); PI(us); PL(" us");
      break; }
    case 'C':
      if (nArg < 4 || arg[0] < 1 || arg[0] > 5) { printErr(22); break; }
      if (arg[1]<SERVO_US_MIN || arg[1]>SERVO_US_MAX || arg[2]<=0 || arg[2]>100) { printErr(22); break; }
      st.homeTag=0;
      { int k = (int)arg[0] - 1; st.center[k] = arg[1]; st.usPerDeg[k] = arg[2]; st.dir[k] = arg[3] < 0 ? -1 : 1; }
      PL("OK (gui W de luu)"); break;
    case 'K':
      for (int k = 0; k < 5; k++) {
        P("C "); PI(k + 1); PC(' '); PF(st.center[k], 1); PC(' '); PF(st.usPerDeg[k], 3); PC(' '); PI(st.dir[k]); PL("");
      }
      break;
    case 'W':                                         /* xoa sector Flash ~1 s -> chi khi robot dung yen */
      if (seg.type != SEG_NONE) { printErr(21); break; }
      if (saveStore()) PL("OK da luu Flash"); else printErr(26);
      break;
    case 'R': setDefaults(); PL("OK mac dinh theo DH/CAD (gui W de luu)"); break;
    case 'Z':                                         /* lap tay don: moi servo o giua hanh trinh = home DH */
      st.homeTag=0;
      stopAll("lap tay don");
      for (int k = 0; k < 5; k++) { st.center[k] = 1500.0f; qCur[k] = 0.0f; }
      saveStore(); attachAll(); writeServos();
      PL("OK 5 servo dang giu 1500 us = tu the HOME cua bang DH (q = 0, g = 0).");
      PL("Noi long vit tay don tung khop, dat robot dung tu the home roi siet lai:");
      PL("  de: q1=0 | canh tay tren: 114.107 do tu +X (khuyu phia sau)");
      PL("  cang tay: +2.524 do | roll DH: 92.026 do | khe kep: 20.4 mm");
      PL("Lech vai do do rang truc servo (25 rang = 14.4 do/rang): khong can lap lai, dung E k d.");
      break;
    case 'I':
      if (!attached) { printErr(20); break; }
      if (seg.type != SEG_NONE) { printErr(21); break; }
      progRun = 0; testIdx = 0; testRun = 1;
      PL("OK kiem tra chieu: ve home, roi lan luot tung khop +20 do va quay lai. Gui S de dung.");
      if (!testNext()) testRun = 0;
      break;
    case 'Y':
      if (nArg < 1 || arg[0] < 1 || arg[0] > 5) { printErr(22); break; }
      if (seg.type != SEG_NONE) { printErr(21); break; }
      { int k = (int)arg[0] - 1; st.dir[k] = (int8_t)-st.dir[k]; st.homeTag=0; saveStore(); writeServos();
        P("OK dao chieu khop "); PI(k + 1); P(", dir = "); PI(st.dir[k]); PL(" (da luu). Gui I de kiem tra lai."); }
      break;
    case 'E':
      if (nArg < 2 || arg[0] < 1 || arg[0] > 5 || fabsf(arg[1]) > 30.0f) { printErr(22); break; }
      if (seg.type != SEG_NONE) { printErr(21); break; }
      { int k = (int)arg[0] - 1;
        float center=st.center[k]+st.dir[k]*st.usPerDeg[k]*arg[1];
        if (center<SERVO_US_MIN || center>SERVO_US_MAX) { printErr(9); break; }
        st.homeTag=0; st.center[k]=center;
        saveStore(); writeServos();
        P("OK home khop "); PI(k + 1); P(" dich "); PF(arg[1], 1); P(" do, center = "); PF(st.center[k], 1); PL(" us (da luu)"); }
      break;
    case 'T':
      if (nArg < 10 || arg[0] < 1 || arg[0] > MAXT) { printErr(22); break; }
      { Task *t = &st.task[(int)arg[0] - 1];
        for (int k = 0; k < 3; k++) { t->pick[k] = arg[1 + k]; t->place[k] = arg[5 + k]; }
        t->psiPick = arg[4]; t->psiPlace = arg[8]; t->gClose = arg[9];
        if ((uint8_t)arg[0] > st.nTasks) st.nTasks = (uint8_t)arg[0]; }
      PL("OK"); break;
    case 'N': if (nArg >= 1 && arg[0] >= 0 && arg[0] <= MAXT) st.nTasks = (uint8_t)arg[0]; PL("OK"); break;
    case 'Q': for (int i = 0; i < st.nTasks; i++) printTask(i); break;
    default: printErr(22);
  }
}

/* ============================== VONG CHINH ============================== */
void Robot_Init(void)
{
  hw_init();
  if (!hw_store_load(&st, sizeof st) || st.magic != MAGIC) setDefaults();
  P(ROBOT_FW_NAME); PL("");
  PL("ROBOT ARM 4 DOF READY"); /* retain host handshake */
  printHelp();
  homePending=validHome(&st);
  homeStart=hw_millis();
  if (homePending) PL("CAD AUTO pending: KEY or S cancels");
  else PL("CAD not confirmed. PWM OFF. Align manually before CAD SAVE.");
  lastTick = hw_millis();
}

void Robot_Loop(void)
{
  watch9();
  int ch;
  while ((ch = hw_getc()) >= 0) {
    if (ch == '\n' || ch == '\r') { if (overflow) {if(guard!=IDLE9)fault9("LOCK overflow");overflow=0;lineLen=0;printErr(22);} else if (lineLen) { lineBuf[lineLen] = 0; handle(lineBuf); lineLen = 0; } }
    else if (lineLen < sizeof(lineBuf) - 1u) lineBuf[lineLen++] = (char)ch;
    else overflow=1;
  }
#if ROBOT_USE_KEY
  uint8_t key = hw_key();
  if (homePending && key) {
    homePending=0;keyPrev=1;PL("STOP CAD AUTO cancelled by KEY");
  }
  if (key && !keyPrev) {
    if(guard!=IDLE9) fault9("LOCK KEY");
    else if(seg.type!=SEG_NONE) stopAll("KEY");
  }
  keyPrev = key;
#endif
  watch9();
  uint32_t now = hw_millis();
  if (homePending && (uint32_t)(now-homeStart)>=ROBOT_HOME_DELAY_MS) {
    homePending=0;
    /* Open loop: the first PWM command goes straight to the saved Home. */
    memset(qCur,0,sizeof qCur);
    attachAll();
    PL("CAD HOME commanded | no encoder feedback");
    now=hw_millis();
  }
  if (now - lastTick >= ROBOT_TICK_MS) {
    lastTick = now;
    tick();
    hw_led(attached && !(seg.type != SEG_NONE && ((now / 200u) & 1u)));  /* sang = bat, nhay = dang chay */
  }
  hw_poll();
}
