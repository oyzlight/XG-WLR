#ifndef STAIR_LAUNCH_H
#define STAIR_LAUNCH_H
#include <math.h>
#ifndef FLAT_RUN_TEST
#define FLAT_RUN_TEST 0
#endif

/* Flat v4 shares the standing jump phase clock. The first frame is at 10 ms. */
#define FLAT_HIP_CAP_NM 6.8f
#define JUMP_THRUST_END_S 0.14f
#define STAIR_JUMP_THRUST_END_S 0.15f
static int JumpThrustActive(float elapsed_s) { return elapsed_s < JUMP_THRUST_END_S; }
static float FlatHipGapDeg(float left, float right)
{
    /* Mirrored motor angles relative to calibrated zero. */
    return fabsf(left + right) * 57.2957795f;
}

/* 100 Hz. Evaluate limits on the approach, before the odometry crossing.
 * Wheel speed is a proxy for ground speed only while rolling without slip. */
static int StairLaunchReady(float gx, float gy, float gz, float wy,
                            float left, float right, float height)
{
    float speed = 0.5f * (right - left);
    return gz < -0.965f && gx >= -0.210f && gx <= 0.087f &&
           fabsf(gy) <= 0.10f && fabsf(wy) <= 0.65f &&
           speed >= 7.5f && speed <= 22.0f && fabsf(right + left) <= 3.0f &&
           height >= 0.118f && height <= 0.132f;
}

/* Use the standing trim on flat ground. Retain rate compensation for stairs. */
static float StairThrustTrimDeg(float wy, float standing_trim)
{
    (void)wy;
    return isfinite(standing_trim) ? standing_trim : 0.0f;
}
#endif
