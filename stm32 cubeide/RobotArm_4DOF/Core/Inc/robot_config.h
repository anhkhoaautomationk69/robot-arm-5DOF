/*
 * robot_config.h - CAU HINH ROBOT ARM 4 DOF tren STM32F411 BlackPill
 * ---------------------------------------------------------------------------
 * Phan cung theo so do RobotArm_STM32_Servo_V2_3 (SchDoc / PcbDoc):
 *   J1 = POWER ONLY. J2 = five S/+5V/GND groups (top view):
 *   M1:1/2/3   M2:4/5/6    M3:7/8/9
 *   M4:10/11/12 M5:13/14/15
 *   Nguon: to ong 5V 10A -> cau chi 10A -> J1 (+5V_SERVO); D1 1N5819 -> +5V_STM (chan 5V BlackPill).
 *   Giao tiep laptop: cong USB-C cua BlackPill (USB CDC = cong COM ao), khong can mach USB-TTL.
 *
 * Firmware tu cau hinh TIM3/TIM4 + chan PB5..PB9 (xem robot_hw.c), nen chi can bat USB CDC trong CubeMX.
 */
#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* Logical joint, label, J2 signal pad, GPIOB pin, timer, channel.
 * One table for hardware routing and USB MAP. M3 drives relative elbow. */
#define ROBOT_SERVO_MAP(X) \
  X(1, "BASE MG996R",     1, 5, 3, 2) \
  X(2, "SHOULDER MG996R", 4, 6, 4, 1) \
  X(3, "ELBOW MG996R",    7, 7, 4, 2) \
  X(4, "ROLL MG90S",     10, 8, 4, 3) \
  X(5, "GRIP MG90S",     13, 9, 4, 4)

#define ROBOT_FW_NAME        "Full Robot 4R + rack gripper - STM32F411 (DH + IK atan2 + quintic + camera)"

/* ---- chu ky dieu khien ---- */
#define ROBOT_TICK_MS        20u      /* 50 Hz = tan so xung servo */

/* ---- an toan khi bat nguon ---- */
#define ROBOT_HOME_DELAY_MS 3000u /* Auto only after confirmed CAD SAVE */
#define ROBOT_ATTACH_STAGGER_MS 150u  /* bat lech tung servo -> 5 servo khong keo dong cung luc (> 10 A) */

/* ---- ngoai vi tren BlackPill ---- */
#define ROBOT_USE_LED        1        /* LED xanh PC13 (muc thap = sang): sang = servo bat, nhay = dang chay */
#define ROBOT_USE_KEY        1        /* nut KEY PA0: nhan = chay chuong trinh P, nhan khi dang chay = dung */

/* ---- servo MG996R / MG90S - verify pulse endpoints ---- */
#define SERVO_US_MIN         500
#define SERVO_US_MAX         2500
#define SERVO_PERIOD_US      20000u   /* 50 Hz */

/* ---- minimum durations; actual times planned from joint speed and acceleration ---- */
#define HAPP        65.0f             /* do cao tiep can / nhac (mm) */
/* 20 mm stock only. gap = 20.4 - 0.20944*g (mm, deg). Contact at g = 1.91.
 * Open -35 -> 27.73 mm, hold 4 -> 19.56 mm, limit 6 -> 19.14 mm.
 * Position limits only, no force feedback. Verify actual travel and heating. */
#define J5_HOLD_DEG 4.0f
#define J5_CUBE_LIMIT_DEG 6.0f
#define G_OPEN      (-35.0f)          /* tay gap mo, rong hon Home */
#define T_MOVE      0.50f              /* s */
#define T_LINE      0.45f
#define T_GRIP      0.40f
/* Provisional motion policy. Degrees/s^3; validate on the physical arm. */
#define MOTION_JERK_LIMITS {1000.f,700.f,800.f,1200.f,1000.f}
#define MOTION_STOP_RCOND 0.010f
#define MOTION_SLOW_RCOND 0.060f
#define MOTION_VIA_DEG 6.0f
#define T_TRANSFER  0.55f

#endif
