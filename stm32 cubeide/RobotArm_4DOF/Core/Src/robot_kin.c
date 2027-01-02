#include "robot_kin.h"
#include <math.h>
#define EPS 0.001f

/* Provisional software bounds, NOT measured servo stops. */
static const float low[4]={-90,-80,-50,-90}, high[4]={90,30,60,90};

float rk_gap(float g) { return GAP_HOME - 2.0f*PINION_R*g*D2R; }
float rk_wrap180(float a) {
  a=fmodf(a,360.0f);
  if(a>180) a-=360;
  if(a<=-180) a+=360;
  return a;
}

/* Signed normal and lateral offsets of TCP after roll. */
static void tool(float psi,float *b,float *y) {
  float t=(ROLL_HOME+psi)*D2R, c=cosf(t), s=sinf(t);
  *b=LA3+TCP_X*c-TCP_Y*s;
  *y=LD3+TCP_X*s+TCP_Y*c;
}

static float radial(const float q[4],float *y,float *z) {
  float u=(E2H+q[1])*D2R, v=(E3H+q[1]+q[2])*D2R, b;
  tool(q[3],&b,y);
  *z=LD1+LA2*sinf(u)+LD4*sinf(v)-b*cosf(v);
  return LA1+LA2*cosf(u)+LD4*cosf(v)+b*sinf(v);
}

void rk_fk(const float q[4],float g,float p[3]) {
  (void)g; /* opposing racks keep the contact midpoint fixed */
  float y,r=radial(q,&y,&p[2]), t=q[0]*D2R;
  p[0]=r*cosf(t)-y*sinf(t);
  p[1]=r*sinf(t)+y*cosf(t);
}

uint8_t rk_qok(const float q[5]) {
  for(int i=0;i<5;i++) if(!isfinite(q[i])) return RK_E_INVALID;
  for(int i=0;i<4;i++) if(q[i]<low[i]-EPS || q[i]>high[i]+EPS) return i+1;
  if(q[4]<GRIP_MIN-EPS || q[4]>GRIP_MAX+EPS || rk_gap(q[4])<0) return RK_E_GRIP;
  float u=(E2H+q[1])*D2R, v=(E3H+q[1]+q[2])*D2R;
  float zw=LD1+LA2*sinf(u)+WRIST_D*sinf(v)-LA3*cosf(v);
  float y,z,r=radial(q,&y,&z);
  if(zw<WRIST_MIN_Z || z<0) return RK_E_WRIST;
  if(r<=EPS) return RK_E_NEAR; /* stay on the forward IK branch */
  return RK_OK;
}

uint8_t rk_ik(const float p[3],float psi,float g,float q[4]) {
  if(!isfinite(psi)||!isfinite(g)||!isfinite(p[0])||!isfinite(p[1])||!isfinite(p[2]))
    return RK_E_INVALID;
  if(fabsf(psi)>90+EPS) return RK_E_Q4;
  float b,y;
  tool(psi,&b,&y);
  float r2=p[0]*p[0]+p[1]*p[1]-y*y;
  if(r2<=0) return RK_E_NEAR;
  float r=sqrtf(r2), x=r-LA1, h=p[2]-LD1;
  /* Collapse the fixed normal offset into a rotated effective link. */
  float l=hypotf(LD4,b), beta=atan2f(-b,LD4);
  float c=(x*x+h*h-LA2*LA2-l*l)/(2*LA2*l);
  if(!isfinite(c) || fabsf(c)>1.000001f) return RK_E_REACH;
  c=fmaxf(-1,fminf(1,c));
  float s=-sqrtf(1-c*c); /* elbow up */
  float u=atan2f(h,x)-atan2f(l*s,LA2+l*c);
  float a[5]={rk_wrap180((atan2f(p[1],p[0])-atan2f(y,r))*R2D),
              rk_wrap180(u*R2D-E2H),
              rk_wrap180((atan2f(s,c)-beta)*R2D+E2H-E3H),psi,g};
  uint8_t e=rk_qok(a);
  if(!e) for(int i=0;i<4;i++) q[i]=a[i];
  return e;
}
