/* One step along a smooth way to a target: limited speed and acceleration, no overshoot. */
#ifndef SMOOTH_H
#define SMOOTH_H

#include <math.h>

static inline float clamp(float v, float lim)
{
    return v > lim ? lim : v < -lim ? -lim : v;
}

static inline void smooth_step(float *at, float *vel, float target, float speed, float accel, float dt)
{
    const float left = target - *at;
    if (fabsf(left) < 1e-5f && fabsf(*vel) <= accel * dt) {
        *at = target;
        *vel = 0;
        return;
    }
    /* fastest speed from which it can still stop in time, allowing for the step length */
    const float a = accel * dt / 2, most = fminf(speed, sqrtf(a * a + 2 * accel * fabsf(left)) - a);
    const float want = copysignf(most, left);
    *vel += clamp(want - *vel, accel * dt);
    if (fabsf(*vel * dt) >= fabsf(left) && *vel * left > 0) {
        *at = target;
        *vel = 0;
    } else {
        *at += *vel * dt;
    }
}

#endif
