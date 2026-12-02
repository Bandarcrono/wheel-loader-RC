/* PID with output limit and clamping anti-windup. One struct per wheel, gains shared. */
#include "robot.h"

float Kp = KP_INIT, Ki = KI_INIT, Kd = KD_INIT;   /* PROVISIONAL */

float pid_step(struct pid *p, float e)
{
    p->integ += Ki * e * TS;                    /* I term: integral uses TS */
    float deriv = (e - p->prev_err) / TS;       /* D term: derivative uses TS */
    p->prev_err = e;

    float out = Kp * e + p->integ + Kd * deriv;

    /* Output limit + anti-windup: if saturated, undo this step's integration */
    if (out > U_MAX)  { out = U_MAX;  p->integ -= Ki * e * TS; }
    if (out < -U_MAX) { out = -U_MAX; p->integ -= Ki * e * TS; }
    return out;
}

void pid_reset(struct pid *p)
{
    p->integ = 0;
    p->prev_err = 0;
}
