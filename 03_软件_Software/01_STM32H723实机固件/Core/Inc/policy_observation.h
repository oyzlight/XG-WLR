#ifndef POLICY_OBSERVATION_H
#define POLICY_OBSERVATION_H

#include "motor_direction.h"

#define POLICY_HIP_COUNT 4U
#define POLICY_WHEEL_COUNT 2U
#define POLICY_MOTOR_MAX_AGE_MS 50U

typedef enum {
  POLICY_WHEEL_LEFT = 0,
  POLICY_WHEEL_RIGHT
} PolicyWheelIndex;

typedef struct {
  /* Policy coordinates, unscaled rad/s: forward is left -, right +. */
  float velocity_rad_s[POLICY_WHEEL_COUNT];
} PolicyWheelFeedback;

/* Policy order, distinct from MotorIndex and CAN IDs. */
typedef enum {
  POLICY_HIP_LEFT_1 = 0,
  POLICY_HIP_LEFT_2,
  POLICY_HIP_RIGHT_1,
  POLICY_HIP_RIGHT_2
} PolicyHipIndex;

typedef struct {
  float position_rad[POLICY_HIP_COUNT];
  float velocity_rad_s[POLICY_HIP_COUNT];
} PolicyHipFeedback;

/* Read raw motor feedback, apply direction and subtract mechanical offset.
 * Requires encoder zero at the README's folded-leg calibration pose.
 * Returns HAL_ERROR for missing/invalid/error feedback or unknown direction.
 * Rejects feedback older than POLICY_MOTOR_MAX_AGE_MS and nonfinite data.
 * Status 0 (disabled) and 1 (enabled) may be observed; this is not enable proof.
 * On failure, *feedback is unchanged.
 */
/* Full-revolution hip offset (multiples of 2*pi rad) updated after 180-deg inverted 360-flip. */
extern volatile float policy_hip_rev_offset_rad;

HAL_StatusTypeDef PolicyObservation_ReadHips(PolicyHipFeedback *feedback);

/* Inverse position conversion only; does not send a CAN command.
 * hip is PolicyHipIndex (0..3), not MotorIndex (1..6).
 */
HAL_StatusTypeDef PolicyObservation_HipTargetToMotor(
    PolicyHipIndex hip, float policy_position_rad, float *motor_position_rad);

/* Read both wheel velocities in policy coordinates.
 * Uses the existing motor signs (logical forward positive), then applies
 * left - / right + policy convention. No position offset is needed.
 * Same validity/freshness/unchanged-on-failure rules as ReadHips.
 * Multiply by 0.1 only when placing these velocities in frame35[15,18].
 */
HAL_StatusTypeDef PolicyObservation_ReadWheels(PolicyWheelFeedback *feedback);


/* One frame is assembled at 100 Hz, before the current policy inference. */
#define POLICY_FRAME_DIM 35U
#define POLICY_FRAME_DT_S 0.01f
#define POLICY_ACTION_COUNT 6U
#define POLICY_DEFAULT_HEIGHT_M 0.1613f
#define POLICY_HEIGHT_MIN_M     0.110f
#define POLICY_HEIGHT_MAX_M     0.215f

typedef struct {
  float angular_rad_s[3];       /* Body X forward, Y left, Z up. Unscaled. */
  float gravity[3];             /* Projected gravity direction, upright [0,0,-1]. */
  float cmd_vx_m_s;
  float cmd_wz_rad_s;
  float cmd_height_m;           /* NORMAL default: 0.1613 m. */
  PolicyHipFeedback hips;       /* Already in policy coordinates. */
  PolicyWheelFeedback wheels;   /* Already in policy coordinates. */
  float last_action[POLICY_ACTION_COUNT]; /* Previous raw network output; first = 0. */
  /* LEFT, RIGHT wheel centers in the control body frame, meters.
   * Must come from closed-chain forward kinematics using hips.position_rad.
   * These are NOT coordinates relative to the hip origins.
   */
  float wheel_center_m[POLICY_WHEEL_COUNT][3];
} PolicyFrameInput;

typedef struct {
  float previous_wheel_center_m[POLICY_WHEEL_COUNT][3];
  uint8_t initialized;
} PolicyFrameState;

/* Reset on startup and after discontinuous feedback, missed frames or a reset
 * of encoder coordinates. The first accepted frame has zero point velocity.
 */
void PolicyObservation_ResetFrame(PolicyFrameState *state);

/* Build all 35 entries following README section 5.2, including scaling and
 * geometry. No sensor reads, FK solve, five-frame history, or inference here.
 * Requires a coherent, fresh input snapshot; caller checks sensor validity.
 * Gravity is normalized; a zero vector or any nonfinite value is rejected.
 * Call once per 10 ms; state belongs to that stream and must not be shared
 * between tasks without synchronization. No extra network normalization.
 * HAL_ERROR leaves both state and frame35 unchanged.
 */
HAL_StatusTypeDef PolicyObservation_BuildFrame35(
    PolicyFrameState *state, const PolicyFrameInput *input,
    float frame35[POLICY_FRAME_DIM]);
/* Geometry-only FK in body coordinates; policy angles are already signed
 * and zero-corrected. No second motor transform. Both legs commit together;
 * input unchanged on failure. Does not certify mechanical stops/calibration.
 */
HAL_StatusTypeDef PolicyObservation_ComputeWheelCenters(PolicyFrameInput *input);
/* NORMAL command snapshot. Height range [POLICY_HEIGHT_MIN_M, POLICY_HEIGHT_MAX_M].
 * No clipping; input unchanged on invalid command. vx/wz must be finite.
 */
HAL_StatusTypeDef PolicyObservation_SetNormalCommand(PolicyFrameInput *input,
    float vx_m_s, float wz_rad_s, float height_m);

/* Cached fresh body IMU only; no SPI, extra bias subtraction or rotation.
 * On failure the entire input is unchanged. Other input fields are preserved.
 */
HAL_StatusTypeDef PolicyObservation_ReadIMU(PolicyFrameInput *input);

/* Shared scaling for frame35[0..5]. Rejects nonfinite/zero gravity;
 * output unchanged on failure. Angular rad/s * 0.25, gravity normalized.
 */
HAL_StatusTypeDef PolicyObservation_BuildIMU6(const PolicyFrameInput *input,
                                           float frame6[6]);

/* Read all six fresh cached motor states under one interrupt guard.
 * Preserves the entire input on failure; only hips/wheels change on success.
 */
HAL_StatusTypeDef PolicyObservation_ReadMotors(PolicyFrameInput *input);
/* frame10 = frame35[9..18]: four policy positions, then six speeds * 0.1.
 * No offsets are subtracted from angular velocities. Output unchanged on error.
 */
HAL_StatusTypeDef PolicyObservation_BuildMotor10(const PolicyFrameInput *input,
                                              float frame10[10]);

typedef struct {
  float hip_policy_rad[POLICY_HIP_COUNT];
  float hip_motor_rad[POLICY_HIP_COUNT];
  float wheel_policy_rad_s[POLICY_WHEEL_COUNT];
  float wheel_motor_rad_s[POLICY_WHEEL_COUNT];
} PolicyMotorTarget;

/* Mode-isolated asymmetric tanh mapping:
 *   exec_mode == 0 (NORMAL): widened collision-free hip limits [-19,+33] / [-28,+20] deg
 *   exec_mode == 1 (RECOVER): Golden RecoverV2 hip limits [-13,+33] / [-23,+18] deg
 * Pure calculation: never sends CAN commands.
 * Raw network actions order: L1,L2,Lwheel,R1,R2,Rwheel.
 * Finite values required; entire target unchanged on failure.
 */
HAL_StatusTypeDef PolicyObservation_ActionToTargetForMode(
    const float raw_action[POLICY_ACTION_COUNT], uint32_t exec_mode,
    PolicyMotorTarget *target);
HAL_StatusTypeDef PolicyObservation_NormalActionToTarget(
    const float raw_action[POLICY_ACTION_COUNT], PolicyMotorTarget *target);

#define POLICY_HISTORY_COUNT 5U
#define POLICY_OBS_DIM 186U
/* Oldest -> newest; first accepted frame fills all five slots. Conditions at
 * obs[175..185] are preserved. Caller owns initialized and validates FULL
 * frames before allowing inference; this helper also permits diagnostics.
 */
HAL_StatusTypeDef PolicyObservation_PushFrame35(
    float observation[POLICY_OBS_DIM], const float frame35[POLICY_FRAME_DIM],
    uint8_t *initialized);
#endif /* POLICY_OBSERVATION_H */
