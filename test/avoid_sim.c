/* Integration simulation: real nav/avoidance/odom/PID + motor lag + quantized
 * encoders + a 60 ms ray range to a 20 cm box. No hardware is exercised.
 * Each invocation starts a fresh process so private module state is reset. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "robot.h"

volatile uint32_t ms;
int bno055_ok;
float bno055_heading(void) { return 0; }
static float front = 999;
float ultra_cm(int which) { return which == US_FRONT ? front : 999; }
static int close_n;                             /* same counting as Src/ultrasonic.c */
static void reading(float cm) { front = cm; close_n = cm > 0 && cm <= OBST_STOP_CM ? close_n + 1 : 0; }
int ultra_close(void) { return close_n >= (int)ULTRA_CONFIRM; }
static struct pid pid[2];
static float wheel[2], counts[2], last[2];
static float obstacle_x = 2.0f, rotation;
static int range_override, collision_seen, bypass_seen, return_seen, follow_ticks;
static float override_cm, min_y;
static int glitch, gone;

static void pose(float *x, float *y, float *h)
{
    float c = cosf(rotation), s = sinf(rotation);
    *x = odom_x * c + odom_y * s;
    *y = -odom_x * s + odom_y * c;
    *h = odom_th - rotation;
}

/* Ray/slab intersection with actual (not inflated) obstacle rectangle. */
static float range(void)
{
    float x, y, h; pose(&x, &y, &h);
    float dx = cosf(h), dy = sinf(h);
    x += AVOID_SENSOR_FORWARD_M * dx;
    y += AVOID_SENSOR_FORWARD_M * dy;
    float near = 0, far = 4;
    float o[2] = {x, y}, d[2] = {dx, dy};
    float lo[2] = {obstacle_x, -0.1f}, hi[2] = {obstacle_x + 0.2f, 0.1f};
    for (int j = 0; j < 2; j++) {
        if (fabsf(d[j]) < 1e-6f) { if (o[j] < lo[j] || o[j] > hi[j]) return 999; }
        else {
            float a = (lo[j] - o[j]) / d[j], b = (hi[j] - o[j]) / d[j];
            near = fmaxf(near, fminf(a, b)); far = fminf(far, fmaxf(a, b));
            if (near > far) return 999;
        }
    }
    return near > 0 ? near * 100 : 0.1f;
}

/* Independently inspect all sampled body points, including edges/interior.
 * The small box also gets a 2 cm margin for the collision assertion. */
static void check_collision(void)
{
    float x, y, h; pose(&x, &y, &h);
    for (int i = 0; i <= 20; i++) for (int j = 0; j <= 14; j++) {
        float bx = -AVOID_BODY_REAR_M + (AVOID_BODY_REAR_M + AVOID_BODY_FRONT_M) * i / 20;
        float by = -AVOID_BODY_HALF_WIDTH_M + 2 * AVOID_BODY_HALF_WIDTH_M * j / 14;
        float wx = x + bx * cosf(h) - by * sinf(h);
        float wy = y + bx * sinf(h) + by * cosf(h);
        if (wx >= obstacle_x - .02f && wx <= obstacle_x + .22f && fabsf(wy) <= .12f) collision_seen = 1;
    }
    min_y = fminf(min_y, y);
}

static void tick(FILE *trace)
{
    ms += 10;
    int32_t delta[2];
    for (int s = 0; s < 2; s++) {
        counts[s] += wheel[s] / 60 * COUNTS_PER_REV * TS;
        float n = floorf(counts[s]);
        delta[s] = (int32_t)(n - last[s]); last[s] = n;
    }
    odom_update(delta[0], delta[1]);
    if (ms % 60 == 0 || ms == 10) reading(range_override ? override_cm : range());
    if (glitch && ms == 3000) reading(50);         /* one stray echo, nothing really there */
    if (gone && state == AVOID && avoidance_power_off()) obstacle_x = 1000;   /* it walks away while the car stops */
    nav_step();
    if (state == AVOID) {
        bypass_seen = 1;
        if (!avoidance_power_off()) follow_ticks++;
    } else if (bypass_seen && state == GOTO) return_seen = 1;
    float k = 60 / (PI * WHEEL_DIAM_M);
    float ref[2] = { (v_cmd - w_drive * TRACK_WIDTH_M / 2) * k, (v_cmd + w_drive * TRACK_WIDTH_M / 2) * k };
    for (int s = 0; s < 2; s++) {
        float u;
        if (state == IDLE || state == WAIT || (state == AVOID && avoidance_power_off())) { u = 0; pid_reset(&pid[s]); }
        else u = pid_step(&pid[s], ref[s] - rpm[s]);
        wheel[s] += (1.3f * u - wheel[s]) / .1f * TS;
    }
    check_collision();
    if (trace && ms % 50 == 0) fprintf(trace, "%u,%.5f,%.5f,%.5f,%d,%.2f,%.4f\n", ms, odom_x, odom_y, odom_th, state, front, v_cmd);
}

int main(int argc, char **argv)
{
    const char *mode = argc > 1 ? argv[1] : "goto";
    FILE *trace = argc > 2 ? fopen(argv[2], "w") : NULL;
    if (trace) fputs("ms,x,y,heading,state,front_cm,v_cmd\n", trace);
    odom_zero();
    /* Actual config gains are retained. */
    if (!strcmp(mode, "boundary")) {
        nav_go(6); reading(70.01f); reading(70.01f); nav_step(); assert(state == GO);
        reading(70); nav_step(); assert(state == GO);           /* one reading is not enough */
        reading(999); reading(70); nav_step(); assert(state == GO);   /* a gap resets the count */
        reading(70); nav_step(); assert(state == AVOID);        /* two in a row */
        nav_stop(); assert(state == IDLE && v_cmd == 0);
        puts("PASS threshold: 70.01 stays GO, two readings at 70.00 start AVOID; cancel works"); return 0;
    }
    if (!strcmp(mode, "rotated")) { rotation = PI / 2; odom_th = rotation; }
    if (!strcmp(mode, "slow")) cruise_v = 0.30f;
    if (!strcmp(mode, "close")) obstacle_x = 0.65f;
    if (!strcmp(mode, "glitch")) { glitch = 1; obstacle_x = 1000; }
    if (!strcmp(mode, "gone")) gone = 1;
    if (!strcmp(mode, "go")) nav_go(6);
    else if (!strcmp(mode, "auto")) nav_auto();
    else nav_goto((!strcmp(mode, "end") ? 2.5f : 6) * cosf(rotation), 6 * sinf(rotation));
    int expect_hold = !strcmp(mode, "close") || !strcmp(mode, "end") || !strcmp(mode, "second");
    int cancel = !strcmp(mode, "cancel");
    for (int i = 0; i < 100000 && state != IDLE; i++) {
        if (!strcmp(mode, "second") && follow_ticks >= 100) { range_override = 1; override_cm = 20; }
        if (cancel && follow_ticks >= 100) { nav_stop(); break; }
        tick(trace);
        if (expect_hold && ms >= 10000 && state == AVOID && avoidance_power_off()) break;
    }
    if (trace) fclose(trace);
    float x, y, h; pose(&x, &y, &h);
    printf("%s: state=%d, x=%.3f y=%.3f, right-most=%.3f, bypass=%d returned=%d follow_ticks=%d collision=%d t=%.1f\n",
        mode, state, x, y, min_y, bypass_seen, return_seen, follow_ticks, collision_seen, ms / 1000.0f);
    assert(!collision_seen);
    if (glitch) {                                 /* one stray echo: never stops, drives straight to the goal */
        assert(!bypass_seen && state == IDLE && hypotf(x - 6, y) < .05f); puts("PASS"); return 0;
    }
    if (gone) {                                   /* stops, sees nothing, resumes the same line: no detour */
        assert(bypass_seen && return_seen && state == IDLE && hypotf(x - 6, y) < .05f && min_y > -.05f); puts("PASS"); return 0;
    }
    assert(bypass_seen);
    if (expect_hold) { assert(state == AVOID && avoidance_power_off()); assert(v_cmd == 0 && w_cmd == 0); }
    else if (cancel) { assert(state == IDLE && v_cmd == 0 && w_cmd == 0); }
    else {
        assert(state == IDLE && return_seen);
        assert(min_y < -.45f);
        if (!strcmp(mode, "auto")) assert(hypotf(x, y - 0.75f) < .06f);   /* the route ends at J */
        else assert(hypotf(x - 6, y) < .05f);
    }
    puts("PASS");
    return 0;
}
