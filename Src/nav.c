/* Navigation state machine. Every TS it turns the current state into v_cmd (m/s) and w_cmd (rad/s). */
#include <math.h>
#include <stdio.h>
#include "robot.h"

/* ---------- Route for "auto": Campanario loop, ~140 m, clockwise, A -> I -> H -> G -> C -> B -> J ----------
 * The last line is B -> J. J was 1 m ahead of A (towards I); the line was then made 2.2 m longer in the same direction,
 * and turned 0.5 deg to the right around B: with the 1 deg "trim" that is 1.5 deg on this line only.
 * The car ends 1.30 m ahead of the start mark and 2.19 m to its left.
 * 89 deg right turn at I (91 deg inside the corner): on I -> H the car went too far right, so this line is 1 deg to the left.
 * G -> C is one straight line (decided by the team).
 * Start at A pointing at I. Distances are ESTIMATES from a screenshot: measure the real corners and correct them.
 * Points in metres. (0,0) = where the car is when auto starts, x = the way the robot pointed, y = to its left
 * (so right turns are negative y). stop = 1: waypoint, stop 10 s there.
 * Car steering can't turn sharply: give each waypoint a straight approach of at least ~1 m
 * (add a corner point before it if needed), or the car may pass it by up to its turning radius. */
#define WAYPOINT_WAIT_S 10
static const struct { float x, y; int stop; } route[] = {
    { 38.50f,   0.00f, 0 },     /* I: 38.5 m from A (was 40, shortened 1.5 m by the team) */
    { 39.19f, -39.72f, 0 },     /* H: 39.73 m from I, 1 deg to the left of a square corner */
    { 27.30f, -38.11f, 0 },     /* G */
    {  2.70f, -19.46f, 0 },     /* C: straight from G */
    {  0.00f, -13.51f, 0 },     /* B */
    {  1.30f,   2.19f, 0 },     /* J: line from B through (1, 0), 2.2 m longer, turned 0.5 deg right. Stops here */
};
#define ROUTE_LEN ((int)(sizeof route / sizeof route[0]))

enum state state;
float v_cmd, w_cmd, open_duty;
float steer_cmd, w_drive;
float cruise_v = CRUISE_V;  /* go/goto speed [m/s], "speed" command changes it */
float lookahead = LOOKAHEAD_M, k_turn = K_TURN;   /* "look" and "kt" commands change them */

static float target;        /* GO: distance to reach [m]. TURN: heading to reach [rad] */
static float hold_th;       /* GO: heading to keep while driving straight */
static float goal_x, goal_y;/* GOTO: point to reach */
static float seg_x, seg_y;  /* GOTO: start of the line we follow to the goal */
static uint32_t wait_ticks;
static int step = -1;       /* current route point, -1 = not in auto */
static enum state resume;   /* state to return to after OBSTACLE */

static float wrap(float a)  /* angle to -PI..PI */
{
    while (a > PI) a -= 2 * PI;
    while (a < -PI) a += 2 * PI;
    return a;
}

static float clampf(float x, float lim) { return x > lim ? lim : (x < -lim ? -lim : x); }

void nav_stop(void)              { state = IDLE; step = -1; v_cmd = w_cmd = 0; }
void nav_open(float duty)        { nav_stop(); open_duty = clampf(duty, U_MAX); state = OPEN; }
void nav_manual(float v, float w){ step = -1; v_cmd = v; w_cmd = w; state = MANUAL; }
/* RC drive: speed [m/s] and front wheel angle [rad, + = left], same wheel angle forward and backward
   (the inverse of the Ackermann line at the end of nav_step) */
void nav_drive(float v, float steer) { float vs = fmaxf(fabsf(v), cruise_v * TURN_V / CRUISE_V); nav_manual(v, (v < 0 ? -1 : 1) * vs * tanf(steer) / WHEELBASE_M); }
void nav_go(float metres)        { target = odom_dist + metres; hold_th = odom_th - odom_trim; state = GO; }   /* nose a bit right, so the car goes straight */
void nav_turn(float degrees)     { target = odom_th + degrees * PI / 180; state = TURN; }
void nav_goto(float x, float y)  { seg_x = odom_x; seg_y = odom_y; goal_x = x; goal_y = y; state = GOTO; }

static void start_step(void)
{
    if (step >= ROUTE_LEN) {
        nav_stop();
        printf("# route done x=%.2f y=%.2f\r\n", odom_x, odom_y);
        return;
    }
    nav_goto(route[step].x, route[step].y);
    if (step > 0) { seg_x = route[step - 1].x; seg_y = route[step - 1].y; }   /* follow the route line, not from where we are */
}

void nav_auto(void) { odom_zero(); step = 0; start_step(); }   /* the route starts where the car is when it starts */

/* a move finished: single command -> stop. auto -> wait at a waypoint, then the next point */
static void done(void)
{
    v_cmd = w_cmd = 0;
    if (step < 0) { nav_stop(); return; }
    if (state == GOTO && route[step].stop) {
        printf("# waypoint %d x=%.2f y=%.2f\r\n", step, odom_x, odom_y);
        wait_ticks = (uint32_t)(WAYPOINT_WAIT_S / TS);
        state = WAIT;
        return;
    }
    step++;
    start_step();
}

static int blocked(void) { return ultra_cm(US_FRONT) < OBST_STOP_CM; }

void nav_step(void)
{
    switch (state) {
    case GO: {
        float rem = target - odom_dist;
        if (rem > 0 && blocked()) { v_cmd = w_cmd = 0; resume = GO; state = OBSTACLE; break; }
        if (fabsf(rem) < DIST_TOL_M) { done(); break; }
        v_cmd = clampf(K_DIST * rem, cruise_v);             /* slows down near the target */
        w_cmd = clampf(k_turn * wrap(hold_th - odom_th), TURN_W);   /* keeps the line straight */
        break;
    }
    case TURN: {
        float e = wrap(target - odom_th);
        if (fabsf(e) < ANGLE_TOL) { done(); break; }
        v_cmd = cruise_v * TURN_V / CRUISE_V;               /* a car can't spin in place: turn on an arc, scaled by "speed" */
        w_cmd = clampf(k_turn * e, TURN_W);
        break;
    }
    case GOTO: {
        float dx = goal_x - odom_x, dy = goal_y - odom_y;
        float dist = sqrtf(dx * dx + dy * dy);
        /* line following (pure pursuit): aim at the point `lookahead` metres further along the line from seg to goal,
           so a push sideways steers back onto the line instead of cutting a new diagonal to the goal */
        float lx = goal_x - seg_x, ly = goal_y - seg_y, len = sqrtf(lx * lx + ly * ly) + 1e-6f;
        float t = ((odom_x - seg_x) * lx + (odom_y - seg_y) * ly) / len + lookahead;   /* aim point, metres along the line */
        int pass = step >= 0 && !route[step].stop && step + 1 < ROUTE_LEN;              /* route point on the way: don't stop */
        if (pass && t >= len) { step++; start_step(); break; }  /* aim point reached its end: take the next line at full speed */
        float ax = goal_x, ay = goal_y;                     /* near the end: aim at the goal itself */
        if (t < len) { ax = seg_x + lx * t / len; ay = seg_y + ly * t / len; }
        float e = wrap(atan2f(ay - odom_y, ax - odom_x) - odom_th - odom_trim);           /* angle between our nose and the aim point */
        if (blocked()) { v_cmd = w_cmd = 0; resume = GOTO; state = OBSTACLE; break; }
        /* close and the point is now behind us: we passed it by less than a turning circle, so call it reached
           (a car would otherwise circle around it forever) */
        if (dist < DIST_TOL_M || (dist < 0.3f && fabsf(e) > PI / 2)) { done(); break; }
        w_cmd = clampf(k_turn * e, TURN_W);                 /* always steer at the aim point */
        v_cmd = fabsf(e) > PI / 4 ? cruise_v * TURN_V / CRUISE_V : clampf(pass ? cruise_v : K_DIST * dist, cruise_v);   /* far off: slow, full steering */
        break;
    }
    case WAIT:
        if (--wait_ticks == 0) done();
        break;
    case OBSTACLE:
        /* shortcut: only waits for the obstacle to leave, add the go-around when the 3 ultrasonics are mounted */
        if (!blocked()) state = resume;
        break;
    default:                                                /* IDLE, OPEN, MANUAL: commands stay as set */
        break;
    }

    /* Ackermann: turn rate -> front wheel angle (w = v * tan(steer) / wheelbase), limited by the linkage.
       Below turn speed steer as if at turn speed: else the angle blows up as v -> 0 and the wheels twitch when a go stops.
       w_drive = what the car really turns, used for the rear wheel speeds. */
    float lim = MAX_STEER_DEG * PI / 180;
    float vs = fmaxf(fabsf(v_cmd), cruise_v * TURN_V / CRUISE_V);
    steer_cmd = clampf(atanf(WHEELBASE_M * w_cmd / vs), lim) * (v_cmd < 0 ? -1 : 1);
    w_drive = v_cmd * tanf(steer_cmd) / WHEELBASE_M;
}
