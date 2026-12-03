/* A front range is not an obstacle map. This bounded demonstration assumes a
 * stationary, path-aligned 20 x 20 cm box and a free right-hand corridor.
 * Brake first, verify a conservative footprint against the estimated box,
 * track four arcs + a straight, then return to the ORIGINAL line and goal.
 * A rejected plan or a second close front echo latches a stop until a new command.
 */
#include <math.h>
#include <stdio.h>
#include "robot.h"

#define MAX_POINTS 128
#define SAMPLE_M 0.025f
#define FINISH_M 0.035f

enum phase { OFF, BRAKE, FOLLOW, HOLD };
static enum phase phase;
struct point { float x, y, s; };
static struct point path[MAX_POINTS];
static int count, nearest_seg, quiet_ticks;
static float sx, sy, gx, gy, origin_x, origin_y, axis;
static float box_x0, box_x1, box_y0, box_y1;
static float build_x, build_y, build_h;
static uint32_t started_ms;

static float wrap(float a) { return a - 2 * PI * roundf(a / (2 * PI)); }
static float limit(float x, float lo, float hi) { return fminf(hi, fmaxf(lo, x)); }

void avoidance_cancel(void) { phase = OFF; }
int avoidance_power_off(void) { return phase == BRAKE || phase == HOLD; }

static void hold(const char *why)
{
    phase = HOLD;
    v_cmd = w_cmd = 0;
    printf("# avoid HOLD: %s; s cancels, inspect before a new command\r\n", why);
}

void avoidance_begin(float start_x, float start_y, float goal_x, float goal_y)
{
    sx = start_x; sy = start_y; gx = goal_x; gy = goal_y;
    phase = BRAKE;
    started_ms = ms;
    quiet_ticks = 0;
    v_cmd = w_cmd = 0;
    printf("# avoid: front=%.1f cm; stopping before RIGHT bypass\r\n", ultra_cm(US_FRONT));
}

/* Separating-axis test: oriented chassis rectangle against the inflated box.
 * Box position is deliberately conservative: the echo may hit either edge,
 * so the full configured width is reserved on EACH side of the echo ray. */
static int collision(float x, float y, float h)
{
    float c = cosf(h), s = sinf(h);
    float half_len = (AVOID_BODY_FRONT_M + AVOID_BODY_REAR_M) / 2;
    float centre = (AVOID_BODY_FRONT_M - AVOID_BODY_REAR_M) / 2;
    float dx = x + centre * c - (box_x0 + box_x1) / 2;
    float dy = y + centre * s - (box_y0 + box_y1) / 2;
    float hx = (box_x1 - box_x0) / 2, hy = (box_y1 - box_y0) / 2;
    const float axes[4][2] = { {1, 0}, {0, 1}, {c, s}, {-s, c} };
    for (int i = 0; i < 4; i++) {
        float ax = axes[i][0], ay = axes[i][1];
        float body = half_len * fabsf(ax * c + ay * s)
                   + AVOID_BODY_HALF_WIDTH_M * fabsf(-ax * s + ay * c);
        float obstacle = hx * fabsf(ax) + hy * fabsf(ay);
        if (fabsf(dx * ax + dy * ay) > body + obstacle) return 0;
    }
    return 1;
}

static int add(float x, float y, float h)
{
    if (count >= MAX_POINTS || collision(x, y, h)) return 0;
    float distance = count ? path[count - 1].s
        + hypotf(x - path[count - 1].x, y - path[count - 1].y) : 0;
    path[count++] = (struct point){x, y, distance};
    build_x = x; build_y = y; build_h = h;
    return 1;
}

static int arc(float angle)
{
    float x0 = build_x, y0 = build_y, h0 = build_h;
    float sign = angle < 0 ? -1.0f : 1.0f;
    int n = (int)ceilf(fabsf(angle) * AVOID_RADIUS_M / SAMPLE_M);
    for (int i = 1; i <= n; i++) {
        float h = h0 + angle * i / n;
        float x = x0 + AVOID_RADIUS_M / sign * (sinf(h) - sinf(h0));
        float y = y0 + AVOID_RADIUS_M / sign * (cosf(h0) - cosf(h));
        if (!add(x, y, h)) return 0;
    }
    return 1;
}

static int straight(float length)
{
    float x0 = build_x, y0 = build_y, h = build_h;
    int n = (int)ceilf(length / SAMPLE_M);
    for (int i = 1; i <= n; i++) {
        float d = length * i / n;
        if (!add(x0 + d * cosf(h), y0 + d * sinf(h), h)) return 0;
    }
    return 1;
}

static int plan(float cm)
{
    float lx = gx - sx, ly = gy - sy;
    if (hypotf(lx, ly) < 0.01f) { hold("zero-length original segment"); return 0; }
    axis = atan2f(ly, lx);
    float c = cosf(axis), s = sinf(axis);
    float cross = -(odom_x - sx) * s + (odom_y - sy) * c;
    float heading_error = wrap(odom_th + odom_trim - axis);
    if (fabsf(cross) > AVOID_MAX_CROSS_M || fabsf(heading_error) > AVOID_MAX_HEADING_DEG * PI / 180) {
        hold("not aligned with original segment; no blind turn"); return 0;
    }
    if (AVOID_RADIUS_M < WHEELBASE_M / tanf(MAX_STEER_DEG * PI / 180)) {
        hold("configured arc exceeds steering limit"); return 0;
    }
    origin_x = odom_x; origin_y = odom_y;
    float shift = AVOID_OFFSET_M + cross;
    if (shift <= 0 || shift >= 2 * AVOID_RADIUS_M || AVOID_OFFSET_M >= 2 * AVOID_RADIUS_M) {
        hold("invalid lateral offset"); return 0;
    }
    float range = AVOID_SENSOR_FORWARD_M + cm / 100;
    float margin = AVOID_CLEARANCE_M + AVOID_TRACK_ALLOWANCE_M;
    float hit_x = range * cosf(heading_error), hit_y = range * sinf(heading_error);
    box_x0 = hit_x - margin;
    box_x1 = hit_x + AVOID_OBSTACLE_DEPTH_M + margin;
    box_y0 = hit_y - AVOID_OBSTACLE_WIDTH_M - margin;
    box_y1 = hit_y + AVOID_OBSTACLE_WIDTH_M + margin;

    count = nearest_seg = 0;
    float outward = acosf(1 - shift / (2 * AVOID_RADIUS_M));
    float inward = acosf(1 - AVOID_OFFSET_M / (2 * AVOID_RADIUS_M));
    if (collision(0, 0, heading_error) || !add(0, 0, 0)
        || !arc(-outward) || !arc(outward)) {
        hold("insufficient clearance for right turn"); return 0;
    }
    /* Entire rear of the chassis passes the inflated far face before return. */
    float parallel = fmaxf(0.25f, box_x1 + AVOID_BODY_REAR_M + 0.05f - build_x);
    if (!straight(parallel) || !arc(inward) || !arc(-inward)) {
        hold("bypass cannot clear configured box/envelope"); return 0;
    }
    float available = (gx - origin_x) * c + (gy - origin_y) * s;
    if (build_x + 0.10f > available) {
        hold("too close to waypoint/end for complete bypass"); return 0;
    }
    phase = FOLLOW;
    started_ms = ms;
    printf("# avoid: RIGHT, offset=%.2f m, return in %.2f m, v<=%.2f m/s\r\n",
           AVOID_OFFSET_M, build_x, AVOID_SPEED_MPS);
    return 1;
}

int avoidance_step(void)
{
    v_cmd = w_cmd = 0;
    if (phase == HOLD || phase == OFF) return 0;
    float cm = ultra_cm(US_FRONT);
    int valid = isfinite(cm) && cm > 0 && cm <= 400;
    if (phase == BRAKE) {
        if (fabsf(rpm[LEFT]) < 3 && fabsf(rpm[RIGHT]) < 3) quiet_ticks++;
        else quiet_ticks = 0;
        if (quiet_ticks >= 5 && !(valid && cm <= OBST_STOP_CM)) {
            /* stopped and nothing close ahead any more (it moved, or it was a stray echo): carry on */
            phase = OFF;
            printf("# avoid: nothing ahead after stopping (front=%.1f cm); resuming route\r\n", cm);
            return 1;
        }
        if (quiet_ticks >= 5) {
            plan(cm);
        } else if ((uint32_t)(ms - started_ms) >= AVOID_BRAKE_TIMEOUT_MS) {
            hold("wheels did not stop within the brake timeout");
        }
        return 0;                              /* start moving on the next control tick */
    }
    if (valid && cm <= AVOID_EMERGENCY_CM) { hold("new/close front obstacle during bypass"); return 0; }
    if ((uint32_t)(ms - started_ms) >= AVOID_TIMEOUT_MS) { hold("bypass timeout"); return 0; }

    float c = cosf(axis), s = sinf(axis);
    float px = (odom_x - origin_x) * c + (odom_y - origin_y) * s;
    float py = -(odom_x - origin_x) * s + (odom_y - origin_y) * c;
    float heading = wrap(odom_th + odom_trim - axis);
    /* Check the measured footprint too: stop if tracking consumes the margin. */
    if (collision(px, py, heading)) { hold("tracking reached estimated obstacle margin"); return 0; }

    struct point end = path[count - 1];
    float to_end = hypotf(end.x - px, end.y - py);
    if (to_end < FINISH_M && fabsf(heading) < AVOID_MAX_HEADING_DEG * PI / 180) {
        phase = OFF;
        printf("# avoid: back on original segment; resuming goal\r\n");
        return 1;
    }

    float best = 1e9f, progress = 0;
    int best_seg = nearest_seg;
    for (int i = nearest_seg; i + 1 < count; i++) {
        struct point a = path[i], b = path[i + 1];
        float dx = b.x - a.x, dy = b.y - a.y;
        float t = limit(((px - a.x) * dx + (py - a.y) * dy) / (dx * dx + dy * dy), 0, 1);
        float ex = px - a.x - t * dx, ey = py - a.y - t * dy;
        float dist = ex * ex + ey * ey;
        if (dist < best) { best = dist; best_seg = i; progress = a.s + t * (b.s - a.s); }
    }
    nearest_seg = best_seg;
    if (best > 0.12f * 0.12f) { hold("too far from planned bypass"); return 0; }
    float aim_s = fminf(end.s, progress + AVOID_LOOKAHEAD_M);
    float ax = end.x, ay = end.y;
    for (int i = nearest_seg; i + 1 < count; i++) {
        if (path[i + 1].s >= aim_s) {
            float t = (aim_s - path[i].s) / (path[i + 1].s - path[i].s);
            ax = path[i].x + t * (path[i + 1].x - path[i].x);
            ay = path[i].y + t * (path[i + 1].y - path[i].y);
            break;
        }
    }
    float distance = hypotf(ax - px, ay - py);
    float alpha = wrap(atan2f(ay - py, ax - px) - heading);
    v_cmd = fminf(fminf(cruise_v, AVOID_SPEED_MPS), 2.0f * to_end);
    w_cmd = v_cmd * 2 * sinf(alpha) / fmaxf(distance, 0.05f);
    return 0;
}
