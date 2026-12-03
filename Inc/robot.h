/* Interfaces of all modules. pid/odom/nav are plain C (no STM32 registers) so they also run on a PC (test/sim.c). */
#ifndef ROBOT_H
#define ROBOT_H
#include <stdint.h>
#include "config.h"

enum { LEFT, RIGHT };

/* motor.c - DRV8871 via TIM1 PWM */
void motor_init(void);
void motor_set(int side, float duty);          /* duty -100..100 % */

/* encoder.c - TIM3 (left) / TIM2 (right) */
void encoder_init(void);
int32_t encoder_delta(int side);               /* counts since the last call, + = forward */

/* pid.c */
struct pid { float integ, prev_err; };
extern float Kp, Ki, Kd;                       /* shared by both wheels */
float pid_step(struct pid *p, float e);
void  pid_reset(struct pid *p);

/* odom.c - where the robot is */
extern float rpm[2];                           /* wheel speeds [rpm] */
extern float odom_x, odom_y, odom_th;          /* position [m], heading [rad, + = turning left] */
extern float odom_dist;                        /* distance travelled [m] */
extern float odom_trim;                        /* real direction of travel = odom_th + odom_trim [rad], set by "trim" */
void odom_update(int32_t dl, int32_t dr);
void odom_zero(void);                          /* here and now = (0, 0), heading 0 */

/* nav.c - state machine */
enum state { IDLE, OPEN, MANUAL, GO, TURN, WAIT, OBSTACLE, GOTO, AVOID };
extern enum state state;
extern float v_cmd, w_cmd;                     /* asked speed [m/s] and turn rate [rad/s] */
extern float steer_cmd, w_drive;               /* output: steering angle [rad, + = left] and the turn rate the car really does */
extern float open_duty;                        /* duty used in OPEN state */
extern float cruise_v;                         /* go/goto speed [m/s], set by "speed" */
extern float lookahead, k_turn;                /* goto/auto aim distance [m] ("look"), steering gain ("kt") */
void nav_stop(void);
void nav_open(float duty);
void nav_manual(float v, float w);
void nav_drive(float v, float steer);          /* RC drive: speed [m/s], front wheel angle [rad, + = left] */
void nav_go(float metres);
void nav_turn(float degrees);                  /* -180..180, + = left */
void nav_goto(float x, float y);               /* drive to a point [m] */
void nav_auto(void);                           /* run the route table in nav.c */
void nav_step(void);                           /* call every TS */

/* avoidance.c: bounded right-hand detour, original segment retained. */
void avoidance_begin(float sx, float sy, float gx, float gy);
void avoidance_cancel(void);
int  avoidance_step(void);                     /* 1: back on original line, 0: running/held */
int  avoidance_power_off(void);                /* braking or latched stop: zero motor output */

/* servo.c - steering servo, TIM4_CH1 on PB6 */
void servo_init(void);
void servo_us(float us);                       /* raw pulse, clamped to SERVO_MIN_US..SERVO_MAX_US */
void servo_steer(float rad);                   /* steering angle, + = left */

/* main.c */
extern volatile uint32_t ms;                   /* time since reset [ms] */

/* serial.c - USART2 + HC-12 (UART5) commands, printf to USART2 */
void serial_init(void);
void serial_poll(void);

/* ---------- Optional sensors (switches in config.h) ---------- */
#if USE_BNO055
extern int bno055_ok;                          /* 0: not found or I2C error -> heading from encoders */
void  bno055_init(void);
float bno055_heading(void);                    /* [rad], + = turning left */
void  bno055_print(void);                      /* "imu" command */
#endif

enum { US_FRONT, US_LEFT, US_RIGHT };
#if USE_ULTRASONIC
void  ultra_init(void);
float ultra_cm(int which);                     /* last distance [cm], 999 = no echo */
int   ultra_close(void);                       /* 1: the last ULTRA_CONFIRM front readings were all <= OBST_STOP_CM */
void  ultra_step(void);                        /* call every TS: fires front A3/D9 every 60 ms */
void  ultra_print(void);                       /* "us" command */
#else
#define ultra_cm(which) 999.0f                 /* no sensor: path always clear */
#define ultra_close() 0
#endif

#endif
