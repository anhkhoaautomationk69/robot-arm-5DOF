/* Full Robot - 5 Servos, CAD Home. Angles in degrees, lengths in mm.
 * Standard DH [theta d a alpha], table origin under J1, X forward, Z up:
 * q1                  119.650001  -0.000008314  -90
 * -114.106992-q2        0          110.000651      0
 * -158.417158-q3       15.000031   -0.813166     90
 * 92.026468+q4        178.254833    0              0
 * g drives opposing racks. It is not a serial joint.
 */
#ifndef ROBOT_KIN_H
#define ROBOT_KIN_H
#include <stdint.h>
#define LD1 119.650001f
#define LA1 (-0.000008314f)
#define LA2 110.000650724f
#define LD3 15.000030895f
#define LA3 (-0.813166066f)
#define LD4 178.254832626f
#define E2H 114.106992392f
#define E3H 2.524150655f
#define ROLL_HOME 92.026467921f
#define TCP_X (-0.0000495f)
#define TCP_Y 0.00000549f
#define R2D 57.29577951f
#define D2R 0.01745329252f
#define PINION_R 6.0f
#define GAP_HOME 20.4f
#define GRIP_MAX 56.0f
/* g<0 opens past Home. CAD rack slot allows -98.7 deg (gap 41.1 mm), PWM -90.
 * -40 deg = 28.8 mm. Step there by hand first: G -5, -10 ... -35. */
#define GRIP_MIN (-40.0f)
#define WRIST_MIN_Z 65.0f
#define WRIST_D 95.561902626f
enum { RK_OK=0,RK_E_Q1=1,RK_E_Q2,RK_E_Q3,RK_E_Q4,RK_E_ELBOW,
       RK_E_WRIST,RK_E_GRIP,RK_E_INVALID,RK_E_PWM,RK_E_NEAR,RK_E_REACH };
float rk_gap(float g);
float rk_wrap180(float a);
void rk_fk(const float q[4],float g,float p[3]);
uint8_t rk_qok(const float q[5]);
uint8_t rk_ik(const float p[3],float psi,float g,float q[4]);
#endif
