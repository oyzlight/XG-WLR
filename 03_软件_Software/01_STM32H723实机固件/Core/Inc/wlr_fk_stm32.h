/* Analytical planar closed-chain 6-bar forward kinematics (FK) for STM32H723.
 *
 * Input : policy-space hip angles (q1_rad, q2_rad) for one leg (i.e. q_real - MOTOR_ZERO_X_RAD).
 * Output: wheel center (x, y, z) [m] in the control body frame (+X forward, +Y left, +Z up).
 *
 * Geometry is retained from the supplied analytical model. PC numerical
 * checks and Cortex-M7 compilation passed; MuJoCo agreement and target timing
 * claims from the original file have not been independently reproduced.
 */
#ifndef WLR_FK_STM32_H
#define WLR_FK_STM32_H

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float x;
    float y;
    float z;
} WlrVec3;

/* Reject a 0.1 mm neighborhood of coincident circle centers and tangency.
 * This is a numerical exclusion margin, not a measured mechanical joint limit.
 * Do not bridge a rejected sample with an old wheel-center estimate.
 */
#define WLR_FK_MIN_CENTER_DISTANCE_M 0.0001f
#define WLR_FK_MIN_INTERSECTION_HEIGHT_M 0.0001f

/* STM32H723 float is IEEE754 binary32. Inspect bits rather than isfinite()
 * so checks remain effective with compiler finite-math/fast-math options.
 */
typedef char WlrFKFloatSizeCheck[(sizeof(float) == sizeof(uint32_t)) ? 1 : -1];
static inline bool wlr_fk_is_finite(float value) {
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7F800000U) != 0x7F800000U;
}

typedef struct {
    float q1_min_rad;
    float q1_max_rad;
    float q2_min_rad;
    float q2_max_rad;
} WlrFKJointLimits;

/* Compute wheel center in control body frame (+X fwd, +Y left, +Z up) [m].
 * q1_rad : hip_1 policy angle (L_hip1 or R_hip1, rad)
 * q2_rad : hip_2 policy angle (L_hip2 or R_hip2, rad)
 * is_left: true -> left wheel (y = +0.172 m), false -> right wheel (y = -0.172 m)
 * Returns false for NULL/nonfinite input, nonfinite output, nonintersection
 * or a numerically singular neighborhood. On failure *w_out is unchanged.
 * Circle branches stay C=+1, D=-1. They are NOT selected by previous samples.
 * This geometric solver preserves whole-revolution angles. Control callers
 * should use the limited wrapper below with verified mechanical limits and
 * treat any failure as an invalid observation, resetting derivative/history.
 */
static inline bool wlr_fk_wheel_ctrl(float q1_rad, float q2_rad, bool is_left, WlrVec3 *w_out) {
    WlrVec3 result;
    if (w_out == NULL || !wlr_fk_is_finite(q1_rad) || !wlr_fk_is_finite(q2_rad)) return false;
    /* Zero-pose planar (X_fwd, Z_up) geometry constants [m] from robot_wlr_range_checked */
    const float Ox = +0.00000539f, Oz = -0.01000000f;
    const float os0x = +0.04887422f, os0z = -0.01055037f;
    const float oq0x = -0.04333340f, oq0z = -0.02494426f;
    const float ok0x = -0.09533349f, ok0z = -0.05487737f;
    const float qc0x = +0.05192124f, qc0z = -0.03006966f;
    const float qe0x = -0.02003670f, qe0z = +0.02869722f;
    const float kd0x = -0.02053051f, kd0z = +0.02957192f;
    const float kw0x = +0.11405017f, kw0z = -0.06645719f;

    const float ra_c2 = 0.0036000000f;  /* |SC|^2 = 0.060^2 */
    const float rb_c2 = 0.0036000000f;  /* |QC|^2 = 0.060^2 */
    const float ra_d2 = 0.0036000000f;  /* |ED|^2 = 0.060^2 */
    const float rb_d2 = 0.0012960000f;  /* |KD|^2 = 0.036^2 */

    /* Output links rotate by a = -q1, b = -q2 in the (X_fwd, Z_up) plane */
    const float ca = cosf(-q1_rad), sa = sinf(-q1_rad);
    const float cb = cosf(-q2_rad), sb = sinf(-q2_rad);

    const float sx = Ox + (os0x * ca - os0z * sa);
    const float sz = Oz + (os0x * sa + os0z * ca);
    const float qx = Ox + (oq0x * cb - oq0z * sb);
    const float qz = Oz + (oq0x * sb + oq0z * cb);
    const float kx = Ox + (ok0x * cb - ok0z * sb);
    const float kz = Oz + (ok0x * sb + ok0z * cb);

    /* Loop 1 (C): intersection of circle(S, 0.060) and circle(Q, 0.060), branch = +1 */
    const float d1x = qx - sx, d1z = qz - sz;
    const float dist1 = sqrtf(d1x * d1x + d1z * d1z);
    if (!wlr_fk_is_finite(dist1) || dist1 <= WLR_FK_MIN_CENTER_DISTANCE_M) return false;
    const float inv_d1 = 1.0f / dist1;
    const float u1x = d1x * inv_d1, u1z = d1z * inv_d1;
    const float x1 = 0.5f * dist1;  /* (dist1^2 + ra_c2 - rb_c2) / (2*dist1), ra_c2 == rb_c2 */
    const float h1_sq = ra_c2 - x1 * x1;
    if (!wlr_fk_is_finite(h1_sq) ||
        h1_sq <= WLR_FK_MIN_INTERSECTION_HEIGHT_M * WLR_FK_MIN_INTERSECTION_HEIGHT_M) return false;
    const float h1 = sqrtf(h1_sq);
    /* perp(u) = (-u_z, u_x), branch_c = +1 */
    const float cx = sx + x1 * u1x - h1 * u1z;
    const float cz = sz + x1 * u1z + h1 * u1x;

    /* Rocker rotation from qc0 to qc = C - Q */
    const float qcx = cx - qx, qcz = cz - qz;
    const float inv_rbc2 = 1.0f / rb_c2;
    const float cos_r = (qc0x * qcx + qc0z * qcz) * inv_rbc2;
    const float sin_r = (-qc0z * qcx + qc0x * qcz) * inv_rbc2;
    const float ex = qx + (qe0x * cos_r - qe0z * sin_r);
    const float ez = qz + (qe0x * sin_r + qe0z * cos_r);

    /* Loop 2 (D): intersection of circle(E, 0.060) and circle(K, 0.036), branch = -1 */
    const float d2x = kx - ex, d2z = kz - ez;
    const float dist2_sq = d2x * d2x + d2z * d2z;
    const float dist2 = sqrtf(dist2_sq);
    if (!wlr_fk_is_finite(dist2) || dist2 <= WLR_FK_MIN_CENTER_DISTANCE_M) return false;
    const float inv_d2 = 1.0f / dist2;
    const float u2x = d2x * inv_d2, u2z = d2z * inv_d2;
    const float x2 = (dist2_sq + ra_d2 - rb_d2) * (0.5f * inv_d2);
    const float h2_sq = ra_d2 - x2 * x2;
    if (!wlr_fk_is_finite(h2_sq) ||
        h2_sq <= WLR_FK_MIN_INTERSECTION_HEIGHT_M * WLR_FK_MIN_INTERSECTION_HEIGHT_M) return false;
    const float h2 = sqrtf(h2_sq);
    /* perp(u) = (-u_z, u_x), branch_d = -1 */
    const float dx = ex + x2 * u2x + h2 * u2z;
    const float dz = ez + x2 * u2z - h2 * u2x;

    /* Lower-leg rotation from kd0 to kd = D - K */
    const float kdx = dx - kx, kdz = dz - kz;
    const float inv_rbd2 = 1.0f / rb_d2;
    const float cos_l = (kd0x * kdx + kd0z * kdz) * inv_rbd2;
    const float sin_l = (-kd0z * kdx + kd0x * kdz) * inv_rbd2;

    result.x = kx + (kw0x * cos_l - kw0z * sin_l);
    result.y = is_left ? +0.17200000f : -0.17200000f;
    result.z = kz + (kw0x * sin_l + kw0z * cos_l);
    if (!wlr_fk_is_finite(result.x) || !wlr_fk_is_finite(result.y) ||
        !wlr_fk_is_finite(result.z)) return false;
    *w_out = result;
    return true;
}

/* Supply actual, verified POLICY-coordinate mechanical limits, in radians.
 * Limits and feedback must use the same revolution offset. Do not confuse
 * network action bounds with mechanical stops. No clamping or wrapping is
 * performed; an out-of-range/invalid limit leaves *w_out unchanged.
 */
static inline bool wlr_fk_wheel_ctrl_limited(float q1_rad, float q2_rad,
        bool is_left, const WlrFKJointLimits *limits, WlrVec3 *w_out) {
    if (w_out == NULL || limits == NULL ||
        !wlr_fk_is_finite(q1_rad) || !wlr_fk_is_finite(q2_rad) ||
        !wlr_fk_is_finite(limits->q1_min_rad) || !wlr_fk_is_finite(limits->q1_max_rad) ||
        !wlr_fk_is_finite(limits->q2_min_rad) || !wlr_fk_is_finite(limits->q2_max_rad)) return false;
    if (limits->q1_min_rad > limits->q1_max_rad || limits->q2_min_rad > limits->q2_max_rad ||
        q1_rad < limits->q1_min_rad || q1_rad > limits->q1_max_rad ||
        q2_rad < limits->q2_min_rad || q2_rad > limits->q2_max_rad) return false;
    return wlr_fk_wheel_ctrl(q1_rad, q2_rad, is_left, w_out);
}

#ifdef __cplusplus
}
#endif
#endif /* WLR_FK_STM32_H */
