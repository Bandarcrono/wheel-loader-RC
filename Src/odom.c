/* Odometry: wheel speeds, distance, heading and x/y position from the encoder counts. */
#include <math.h>
#include "robot.h"

float rpm[2];
float odom_x, odom_y, odom_th, odom_dist;
float odom_trim = HEADING_TRIM_DEG * PI / 180;
#if USE_BNO055
static float last_h;                            /* last IMU reading */
#endif

void odom_update(int32_t dl, int32_t dr)
{
    rpm[LEFT]  = dl / COUNTS_PER_REV * 60.0f / TS;
    rpm[RIGHT] = dr / COUNTS_PER_REV * 60.0f / TS;

    float ml = dl / COUNTS_PER_REV * PI * WHEEL_DIAM_M;   /* metres moved by each wheel */
    float mr = dr / COUNTS_PER_REV * PI * WHEEL_DIAM_M;
    float d  = (ml + mr) / 2;

#if USE_BNO055
    if (bno055_ok) {                            /* heading from the IMU (no wheel-slip drift) */
        float h = bno055_heading(), dh = h - last_h;
        last_h = h;
        odom_th += dh - 2 * PI * roundf(dh / (2 * PI));     /* add the change, so 359 -> 1 deg is +2, not -358 */
    } else
#endif
    odom_th += (mr - ml) / TRACK_WIDTH_M;       /* heading from the rear wheel difference */
    odom_dist += d;
    odom_x += d * cosf(odom_th + odom_trim);    /* the car really moves odom_trim to the left of its nose */
    odom_y += d * sinf(odom_th + odom_trim);
}

void odom_zero(void)
{
    odom_x = odom_y = odom_dist = 0;
#if USE_BNO055
    if (bno055_ok) last_h = bno055_heading();
#endif
    odom_th = 0;
}
