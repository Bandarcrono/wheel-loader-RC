/* All settings of the robot in one place. */
#ifndef CONFIG_H
#define CONFIG_H

/* ---------- Sensor switches: change 0 to 1 when the part is wired and its driver file exists ---------- */
#define USE_BNO055      1   /* 1: heading from BNO055 (Src/bno055.c), 0: heading from encoders */
#ifndef USE_ULTRASONIC
#define USE_ULTRASONIC  0   /* 0: no obstacle detection (team decision). 1: front HC-SR04 on A3/D9 + right-hand bypass */
#endif

/* ---------- Timing ---------- */
#define F_CPU        16000000UL   /* default HSI clock, no PLL */
#define TS           0.01f        /* control period [s] = 10 ms */
#define START_DELAY_S 2           /* a move typed while stopped starts this many seconds later (time to put the car down). 0 = no wait */
#define RADIO_TEL_MS  500         /* telemetry line on the HC-12 every this many ms (USB still every 100 ms). "tel" changes it, 0 = off */
#define DRIVE_TIMEOUT_MS 1000     /* f/b/l/r/c drive: stop if nothing arrives for this long (radio lost). 0 = never */

/* ---------- Motor + encoder (GM25-370): CHECK against your motor ---------- */
#define ENC_PPR      11.0f        /* encoder pulses per motor rev, per channel */
#define GEAR_RATIO   47.0f        /* gearbox ratio: 43 by test (go 7 with 34 drove 5.5 m, 34 x 7 / 5.5 = 43) */
#define COUNTS_PER_REV (4.0f * ENC_PPR * GEAR_RATIO)
#define L_SIGN       1            /* set to -1 if "u 20" makes the LEFT wheel go backwards */
#define R_SIGN       1            /* set to -1 if "u 20" makes the RIGHT wheel go backwards */

/* ---------- Chassis: calibrate with the two floor tests in README.md ---------- */
#define WHEEL_DIAM_M   0.086f     /* wheel diameter with tyre [m], measured ~86 mm, not calibrated yet */
#define TRACK_WIDTH_M  0.195f     /* REAR wheels, centre of left tyre to centre of right tyre [m], measured 19.5 cm */
#define WHEELBASE_M    0.185f     /* centre bolt of the big steering gear (axle pivot) to the rear wheel centres [m], measured 18.5 cm */

/* ---------- Steering servo MG996R on D10 (PB6, TIM4_CH1, 50 Hz): find the limits with "sv" ----------
 * The servo's small gear turns the big toothed sector, which turns the WHOLE front axle around its centre.
 * So the axle turns less than the servo (gear reduction) and the other way round (gear pair). */
#define SERVO_CENTER_US  1675     /* pulse with the front axle straight [us]. 1650 by eye; go 7 logs needed a steady 1.3 deg correction = 25 us */
#define SERVO_MIN_US     1375     /* RIGHT limit: 20 deg right at 1375, by test */
#define SERVO_MAX_US     2050     /* LEFT limit: 20 deg left at 2050, by test */
/* the limits are where the axle is at MAX_STEER_DEG, so the scale per side follows from them (the gears are not symmetric) */
#define SERVO_US_PER_DEG_L ((SERVO_MAX_US - SERVO_CENTER_US) / MAX_STEER_DEG)   /* higher pulse = left */
#define SERVO_US_PER_DEG_R ((SERVO_CENTER_US - SERVO_MIN_US) / MAX_STEER_DEG)   /* lower pulse = right */
#define MAX_STEER_DEG    20.0f    /* front axle angle limit used by the navigation [deg]: both sides reach 20 by test */

/* ---------- BNO055 ---------- */
#define IMU_SIGN         -1       /* BNO heading grows clockwise; we use + = left. Flip if heading_deg turns the wrong way */

/* ---------- Wheel speed PID (PROVISIONAL gains, change live with p/i/d commands) ---------- */
#define KP_INIT      8.0f
#define KI_INIT      7.0f         /* navigation needs I so the wheels really reach the asked speed */
#define KD_INIT      0.2f
#define U_MAX        100.0f       /* output limit [% duty] */

/* ---------- Navigation (PROVISIONAL) ---------- */
#define CRUISE_V     0.60f        /* forward speed in go/goto/auto at reset [m/s] = speed 100 (= MAX_V), change live with "speed <0-100>" */
#define MAX_V        0.60f        /* "speed 100" = this [m/s] (motors top out ~0.6 m/s with no load, with gear 43) */
#define TURN_W       1.0f         /* max turn rate [rad/s] */
#define K_DIST       2.0f         /* slow down near the target: v = K_DIST * remaining */
#define K_TURN       3.0f         /* turn rate = K_TURN * heading error, at reset; change live with "kt" */
#define HEADING_TRIM_DEG 0.0f    /* the car drifts this many degrees to the LEFT of where it thinks it goes: the whole map is turned
                                    this much to the right to cancel it. Negative = drifts right. Change live with "trim" */
#define LOOKAHEAD_M  0.30f        /* goto/auto aim this far ahead on the line [m]: bigger = smoother, smaller = tighter. "look" */
#define TURN_V       0.30f        /* speed while turning on an arc (turn, sharp goto) at reset [m/s], scales with "speed". Keep = CRUISE_V / 2 */
#define DIST_TOL_M   0.02f        /* "arrived" tolerance */
#define ANGLE_TOL    0.035f       /* "turned" tolerance [rad] = 2 deg */
#define OBST_STOP_CM 70.0f        /* obstacle detected at this distance or closer [cm] */
#define ULTRA_PERIOD_MS 60u      /* one front measurement every 60 ms */
#define ULTRA_TIMEOUT_MS 30u     /* discard an incomplete echo after 30 ms */
#define ULTRA_CONFIRM   2u       /* readings in a row at or under OBST_STOP_CM before the car reacts: one stray echo is ignored */

/* Front-only, RIGHT-hand bypass of a small stationary box.
 * These chassis/sensor envelope values are starting estimates: MEASURE them.
 * All body distances below are relative to the rear-axle odometry origin. */
#define AVOID_OBSTACLE_WIDTH_M 0.20f
#define AVOID_OBSTACLE_DEPTH_M 0.20f
#define AVOID_SENSOR_FORWARD_M WHEELBASE_M
#define AVOID_BODY_FRONT_M 0.28f
#define AVOID_BODY_REAR_M  0.10f
#define AVOID_BODY_HALF_WIDTH_M 0.13f
#define AVOID_CLEARANCE_M 0.06f
#define AVOID_TRACK_ALLOWANCE_M 0.03f
#define AVOID_OFFSET_M 0.55f       /* right of the original segment */
#define AVOID_RADIUS_M 0.55f       /* must exceed wheelbase / tan(max steering) */
#define AVOID_SPEED_MPS 0.15f
#define AVOID_LOOKAHEAD_M 0.15f
#define AVOID_EMERGENCY_CM 35.0f   /* during bypass: latch a stop, do not reverse */
#define AVOID_MAX_CROSS_M 0.10f    /* no blind bypass when already far off the line */
#define AVOID_MAX_HEADING_DEG 8.0f
#define AVOID_BRAKE_TIMEOUT_MS 2000u
#define AVOID_TIMEOUT_MS 60000u

#define PI 3.14159265f
#endif
