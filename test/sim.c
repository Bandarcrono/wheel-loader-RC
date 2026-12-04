/* PC test of pid.c + odom.c + nav.c against a simple motor model. Run from the project folder:
 *   gcc -IInc test/sim.c Src/pid.c Src/odom.c Src/nav.c Src/avoidance.c -lm -o sim && ./sim */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "robot.h"
volatile uint32_t ms;

#if USE_BNO055                                  /* fake IMU: off for the drive tests, used once for the wrap check */
int bno055_ok;
static float fake_h;
float bno055_heading(void) { return fake_h; }
#endif
#if USE_ULTRASONIC                              /* fake ultrasonics: path always clear */
float ultra_cm(int which) { (void)which; return 999.0f; }
int   ultra_close(void) { return 0; }
#endif

static struct pid pid[2];
static float w[2], cnt[2], last[2];             /* wheel rpm, encoder counts */

static void tick(void)
{
    ms += 10;
    int32_t d[2];
    for (int s = 0; s < 2; s++) {
        cnt[s] += w[s] / 60 * COUNTS_PER_REV * TS;
        float c = floorf(cnt[s]);
        d[s] = (int32_t)(c - last[s]);
        last[s] = c;
    }
    odom_update(d[0], d[1]);
    nav_step();
    float k = 60.0f / (PI * WHEEL_DIAM_M);
    float ref[2] = { (v_cmd - w_drive * TRACK_WIDTH_M / 2) * k, (v_cmd + w_drive * TRACK_WIDTH_M / 2) * k };
    for (int s = 0; s < 2; s++) {
        float u = 0;
        if (state == IDLE || state == WAIT) pid_reset(&pid[s]); else u = pid_step(&pid[s], ref[s] - rpm[s]);
        w[s] += (1.3f * u - w[s]) / 0.1f * TS;  /* 130 rpm at 100 %, time constant 100 ms */
    }
}

static float run(void) { int n = 0; while (state != IDLE && n < 100000) { tick(); n++; } return n * TS; }

int main(void)
{
    odom_trim = 0;                              /* the checks below are for a car with no drift */
    cruise_v = 0.30f; Kp = 5; Ki = 2; Kd = 0;   /* fixed here: the tuning in config.h changes, the logic under test does not */
    nav_go(2); float t = run();
    printf("go 2:    dist=%.3f m heading=%.1f deg in %.1f s\n", odom_dist, odom_th * 180 / PI, t);
    assert(fabsf(odom_dist - 2) < 0.03f);

    nav_turn(90); t = run();
    printf("turn 90: heading=%.1f deg in %.1f s\n", odom_th * 180 / PI, t);
    assert(fabsf(odom_th * 180 / PI - 90) < 3);

    odom_zero();
    nav_goto(-1, 2); t = run();                 /* point behind and to the left: arcs around (car steering) */
    printf("goto -1 2: x=%.2f y=%.2f in %.1f s\n", odom_x, odom_y, t);
    assert(fabsf(odom_x + 1) < 0.05f && fabsf(odom_y - 2) < 0.05f);

    odom_zero();
    nav_auto(); t = run();
    printf("auto:    end at x=%.2f y=%.2f heading=%.1f deg in %.1f s\n", odom_x, odom_y, odom_th * 180 / PI, t);
    assert(fabsf(odom_x) < 0.05f && fabsf(odom_y - 0.75f) < 0.05f);    /* Campanario loop: ends at J */

    odom_zero();                                /* line following: pushed 30 cm to the left at the start, */
    nav_auto(); odom_y = 0.3f;                  /* it must steer back onto the line y = 0, not cut a diagonal */
    float y_at_2 = 1, max_x = 0;
    for (int n = 0; state != IDLE && n < 100000; n++) {
        tick();
        if (fabsf(odom_x - 2) < 0.01f && odom_dist < 3) y_at_2 = odom_y;    /* first leg only: the loop passes x = 2 again */
        if (odom_y > -2 && odom_x > max_x) max_x = odom_x;    /* only around corner I: H can be further out than I */
    }
    printf("pushed:  y at x=2 m: %.3f, corner overshoot to x=%.2f, end x=%.2f y=%.2f\n", y_at_2, max_x, odom_x, odom_y);
    assert(fabsf(y_at_2) < 0.03f && fabsf(odom_x) < 0.05f && fabsf(odom_y - 0.75f) < 0.05f);
    assert(max_x < 39.5f);                      /* corner I (x = 38.5): stays inside a +-1 m walkway */
    odom_zero(); odom_trim = 2 * PI / 180;      /* car that drifts 2 deg left: go must turn the nose 2 deg right and end on the line */
    nav_go(5); run();
    printf("trim 2:  y=%.3f m heading=%.1f deg after go 5\n", odom_y, odom_th * 180 / PI);
    assert(fabsf(odom_y) < 0.03f && fabsf(odom_th * 180 / PI + 2) < 0.5f);
    odom_zero(); nav_goto(5, 0); run();         /* same for goto: ends on the point */
    assert(fabsf(odom_x - 5) < 0.05f && fabsf(odom_y) < 0.03f);
#if USE_BNO055
    bno055_ok = 1; fake_h = 350 * PI / 180; odom_zero();
    fake_h = -170 * PI / 180; odom_update(0, 0);           /* 350 -> 190 deg = turned 160 deg clockwise */
    printf("imu wrap: heading=%.1f deg (want -160)\n", odom_th * 180 / PI);
    assert(fabsf(odom_th * 180 / PI + 160) < 0.1f);
#endif
    printf("steering at the end: %.1f deg\n", steer_cmd * 180 / PI);
    puts("ALL CHECKS PASSED");
    return 0;
}
