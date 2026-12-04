/**
 * RC tractor - NUCLEO-F446RE, bare-metal CMSIS.
 * Two wheel-speed PID loops (encoders) + odometry + navigation state machine.
 * Settings and sensor switches: Inc/config.h. Commands and wiring: README.md.
 *
 * Every TS (10 ms):  encoders (+ BNO055) -> odometry -> state machine (v, w) -> steering servo + rear wheel rpm -> PID -> PWM
 */
#include <stdio.h>
#include "stm32f446xx.h"
#include "robot.h"

volatile uint32_t ms;                           /* time since reset [ms] */
static volatile uint8_t  tick;                  /* set every TS */

/* Runs from the startup code before main: hard-float build needs the FPU on */
void SystemInit(void)
{
    SCB->CPACR |= (0xFu << 20);
}

void SysTick_Handler(void)
{
    ms += (uint32_t)(TS * 1000);
    tick = 1;
}

int main(void)
{
    static struct pid pid[2];
    float ref[2], u[2] = { 0, 0 };
    uint8_t n = 0;

    motor_init();
    encoder_init();
    serial_init();
    servo_init();
#if USE_BNO055
    bno055_init();
#endif
    odom_zero();
#if USE_ULTRASONIC
    ultra_init();
#endif
    SysTick_Config((uint32_t)(F_CPU * TS));
    printf("# t_ms,state,x_m,y_m,heading_deg,refL,rpmL,refR,rpmR,uL,uR,steer_deg\r\n");

    for (;;) {
        serial_poll();
        if (!tick) continue;
        tick = 0;

        /* 1. feedback */
#if USE_ULTRASONIC
        ultra_step();
#endif
        int32_t dl = encoder_delta(LEFT), dr = encoder_delta(RIGHT);
        odom_update(dl, dr);

        /* 2. decide speed and turn rate */
        nav_step();

        /* 3. steering + rear wheel references in rpm (outer wheel faster in a curve) */
        if (state != IDLE && state != OPEN) servo_steer(steer_cmd);   /* IDLE/OPEN: servo stays where sv/st put it */
        float k = 60.0f / (PI * WHEEL_DIAM_M);
        ref[LEFT]  = (v_cmd - w_drive * TRACK_WIDTH_M / 2) * k;
        ref[RIGHT] = (v_cmd + w_drive * TRACK_WIDTH_M / 2) * k;

        /* 4. wheel control */
        for (int s = LEFT; s <= RIGHT; s++) {
            if (state == IDLE || state == WAIT || (state == AVOID && avoidance_power_off()))
                                   { u[s] = 0; pid_reset(&pid[s]); }   /* motors off: stopped, waiting at a waypoint, bypass braking/hold */
            else if (state == OPEN) u[s] = open_duty;
            else                    u[s] = pid_step(&pid[s], ref[s] - rpm[s]);
            motor_set(s, u[s]);
        }

        /* 5. telemetry every 100 ms */
        if (++n >= 10) {
            n = 0;
            printf("%lu,%d,%.2f,%.2f,%.1f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.1f\r\n", ms, state, odom_x, odom_y,
                   odom_th * 180 / PI, ref[LEFT], rpm[LEFT], ref[RIGHT], rpm[RIGHT], u[LEFT], u[RIGHT],
                   steer_cmd * 180 / PI);
        }
    }
}
