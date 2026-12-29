#include "policy_observation.h"
#include "wlr_fk_stm32.h"
#include "imu_frame.h"
#include "imu_attitude.h"
#include <stddef.h>
#include <float.h>
#include <math.h>
#include <string.h>

/* Policy order: L1, L2, R1, R2. Direction signs come from motor_direction.c.
 * [实机装机提醒] 前髋是矮齿轮、后髋是高齿轮：
 *   - L1 / R1 (HIP_1, Input_A, offset +0.26261 rad): 前髋【矮齿轮】(内层 12.5 mm，驱动短曲柄)
 *   - L2 / R2 (HIP_2, Input_B, offset -0.47976 rad): 后髋【高齿轮】(外层 21.4 mm，驱动大腿主连杆)
 */
static const uint8_t hip_motor_index[POLICY_HIP_COUNT] = {
  MOTOR_LEFT_HIP_1, MOTOR_LEFT_HIP_2,
  MOTOR_RIGHT_HIP_1, MOTOR_RIGHT_HIP_2
};

/* README calibration: q_policy = DIR * q_raw - X.
 * These defaults apply only to the documented folded-leg encoder zero.
 * Confirm the real mechanical zero before using these values for control.
 */
static const float hip_zero_offset_rad[POLICY_HIP_COUNT] = 
{+0.26261f, -0.47976f, +0.26261f, -0.47976f};
volatile float policy_hip_rev_offset_rad = 0.0f;

static int policy_frame_finite(float value);

static int policy_motor_usable(const DM_MotorState *state)
{
  return state->valid && (state->error == 0U || state->error == 1U) &&
         ((int32_t)(HAL_GetTick() - state->last_rx_ms) <= (int32_t)POLICY_MOTOR_MAX_AGE_MS) &&
         policy_frame_finite(state->position_rad) &&
         policy_frame_finite(state->velocity_rad_s);
}

HAL_StatusTypeDef PolicyObservation_ReadHips(PolicyHipFeedback *feedback)
{
  PolicyHipFeedback converted;
  DM_MotorState state;
  uint32_t i;

  if (feedback == NULL) return HAL_ERROR;

  for (i = 0U; i < POLICY_HIP_COUNT; ++i) {
    int8_t sign = MotorDirection_GetSign(hip_motor_index[i]);
    if ((sign != 1 && sign != -1) ||
        DM_MotorGetState(hip_motor_index[i], &state) != HAL_OK ||
        !policy_motor_usable(&state)) {
      return HAL_ERROR;
    }
    converted.position_rad[i] = (float)sign * state.position_rad
                                - hip_zero_offset_rad[i] - policy_hip_rev_offset_rad;
    converted.velocity_rad_s[i] = (float)sign * state.velocity_rad_s;
  }

  *feedback = converted;
  return HAL_OK;
}

HAL_StatusTypeDef PolicyObservation_HipTargetToMotor(
    PolicyHipIndex hip, float policy_position_rad, float *motor_position_rad)
{
  int8_t sign;
  if (motor_position_rad == NULL || (uint32_t)hip >= POLICY_HIP_COUNT ||
      !policy_frame_finite(policy_position_rad)) {
    return HAL_ERROR;
  }
  sign = MotorDirection_GetSign(hip_motor_index[hip]);
  if (sign != 1 && sign != -1) return HAL_ERROR;

  *motor_position_rad = (float)sign *
                       (policy_position_rad + policy_hip_rev_offset_rad + hip_zero_offset_rad[hip]);
  return HAL_OK;
}

HAL_StatusTypeDef PolicyObservation_ReadWheels(PolicyWheelFeedback *feedback)
{
  static const uint8_t wheel_motor_index[POLICY_WHEEL_COUNT] = {
    MOTOR_LEFT_WHEEL, MOTOR_RIGHT_WHEEL
  };
  static const float forward_to_policy[POLICY_WHEEL_COUNT] = {-1.0f, +1.0f};
  PolicyWheelFeedback converted;
  DM_MotorState state;
  uint32_t i;

  if (feedback == NULL) return HAL_ERROR;
  for (i = 0U; i < POLICY_WHEEL_COUNT; ++i) {
    int8_t sign = MotorDirection_GetSign(wheel_motor_index[i]);
    if ((sign != 1 && sign != -1) ||
        DM_MotorGetState(wheel_motor_index[i], &state) != HAL_OK ||
        !policy_motor_usable(&state)) {
      return HAL_ERROR;
    }
    converted.velocity_rad_s[i] = forward_to_policy[i] * (float)sign *
                                 state.velocity_rad_s;
  }
  *feedback = converted;
  return HAL_OK;
}

/* Geometry and scaling from README_STM32H723.md, section 5.2. */
static int policy_frame_finite(float value)
{
  return value == value && value <= FLT_MAX && value >= -FLT_MAX;
}

HAL_StatusTypeDef PolicyObservation_ComputeWheelCenters(PolicyFrameInput *input)
{
  WlrVec3 left, right;
  if (input == NULL) return HAL_ERROR;
  if (!wlr_fk_wheel_ctrl(input->hips.position_rad[0], input->hips.position_rad[1], true, &left) ||
      !wlr_fk_wheel_ctrl(input->hips.position_rad[2], input->hips.position_rad[3], false, &right))
    return HAL_ERROR;
  input->wheel_center_m[0][0] = left.x;
  input->wheel_center_m[0][1] = left.y;
  input->wheel_center_m[0][2] = left.z;
  input->wheel_center_m[1][0] = right.x;
  input->wheel_center_m[1][1] = right.y;
  input->wheel_center_m[1][2] = right.z;
  return HAL_OK;
}

HAL_StatusTypeDef PolicyObservation_SetNormalCommand(PolicyFrameInput *input,
    float vx_m_s, float wz_rad_s, float height_m)
{
  if (input == NULL || !policy_frame_finite(vx_m_s) ||
      !policy_frame_finite(wz_rad_s) || !policy_frame_finite(height_m) ||
      height_m < POLICY_HEIGHT_MIN_M || height_m > 0.260f) return HAL_ERROR;
  input->cmd_vx_m_s = vx_m_s;
  input->cmd_wz_rad_s = wz_rad_s;
  input->cmd_height_m = height_m;
  return HAL_OK;
}

HAL_StatusTypeDef PolicyObservation_ReadMotors(PolicyFrameInput *input)
{
  PolicyHipFeedback hips;
  PolicyWheelFeedback wheels;
  HAL_StatusTypeDef hs, ws;
  uint32_t primask;
  if (input == NULL) return HAL_ERROR;
  primask = __get_PRIMASK();
  __disable_irq();
  hs = PolicyObservation_ReadHips(&hips);
  ws = PolicyObservation_ReadWheels(&wheels);
  __set_PRIMASK(primask);
  if (hs != HAL_OK || ws != HAL_OK) return HAL_ERROR;
  input->hips = hips;
  input->wheels = wheels;
  return HAL_OK;
}

HAL_StatusTypeDef PolicyObservation_BuildMotor10(const PolicyFrameInput *input,
                                              float frame10[10])
{
  static const uint8_t hip_speed_slot[POLICY_HIP_COUNT] = {4U,5U,7U,8U};
  float result[10];
  uint32_t i;
  if (input == NULL || frame10 == NULL) return HAL_ERROR;
  for (i = 0U; i < POLICY_HIP_COUNT; ++i) {
    if (!policy_frame_finite(input->hips.position_rad[i]) ||
        !policy_frame_finite(input->hips.velocity_rad_s[i])) return HAL_ERROR;
    result[i] = input->hips.position_rad[i];
    result[hip_speed_slot[i]] = input->hips.velocity_rad_s[i] * 0.1f;
  }
  for (i = 0U; i < POLICY_WHEEL_COUNT; ++i) {
    if (!policy_frame_finite(input->wheels.velocity_rad_s[i])) return HAL_ERROR;
  }
  result[6] = input->wheels.velocity_rad_s[0] * 0.1f;
  result[9] = input->wheels.velocity_rad_s[1] * 0.1f;
  memcpy(frame10, result, sizeof(result));
  return HAL_OK;
}

HAL_StatusTypeDef PolicyObservation_ActionToTargetForMode(
    const float raw_action[POLICY_ACTION_COUNT], uint32_t exec_mode,
    PolicyMotorTarget *target)
{
  static const uint8_t hip_col[POLICY_HIP_COUNT] = {0U,1U,3U,4U};
  static const float lo_deg_normal[POLICY_HIP_COUNT]  = {-19.0f,-28.0f,-19.0f,-28.0f};
  static const float hi_deg_normal[POLICY_HIP_COUNT]  = {33.0f,20.0f,33.0f,20.0f};
  static const float lo_deg_recover[POLICY_HIP_COUNT] = {-13.0f,-23.0f,-13.0f,-23.0f};
  static const float hi_deg_recover[POLICY_HIP_COUNT] = {33.0f,18.0f,33.0f,18.0f};
  const float *lo_deg = (exec_mode == 1U) ? lo_deg_recover : lo_deg_normal;
  const float *hi_deg = (exec_mode == 1U) ? hi_deg_recover : hi_deg_normal;
  static const uint8_t wheel_index[POLICY_WHEEL_COUNT] = {MOTOR_LEFT_WHEEL,MOTOR_RIGHT_WHEEL};
  static const float forward_to_policy[POLICY_WHEEL_COUNT] = {-1.0f,+1.0f};
  PolicyMotorTarget converted;
  uint32_t i;
  if (raw_action == NULL || target == NULL) return HAL_ERROR;
  for (i = 0U; i < POLICY_ACTION_COUNT; ++i) {
    if (!policy_frame_finite(raw_action[i])) return HAL_ERROR;
  }
  for (i = 0U; i < POLICY_HIP_COUNT; ++i) {
    float u = tanhf(raw_action[hip_col[i]]);
    float lo = lo_deg[i] * 0.01745329252f;
    float hi = hi_deg[i] * 0.01745329252f;
    converted.hip_policy_rad[i] = 0.1f +
        (u >= 0.0f ? u * (hi - 0.1f) : u * (0.1f - lo));
    if (PolicyObservation_HipTargetToMotor((PolicyHipIndex)i,
          converted.hip_policy_rad[i], &converted.hip_motor_rad[i]) != HAL_OK)
      return HAL_ERROR;
  }
  for (i = 0U; i < POLICY_WHEEL_COUNT; ++i) {
    int8_t sign = MotorDirection_GetSign(wheel_index[i]);
    float u = raw_action[i == 0U ? 2U : 5U];
    const float limit = 1.6f; /* +-192 rpm: exact NORMAL training clip */
    if (sign != 1 && sign != -1) return HAL_ERROR;
    if (u > limit) u = limit;
    if (u < -limit) u = -limit;
    converted.wheel_policy_rad_s[i] = u * 12.5663706144f;
    converted.wheel_motor_rad_s[i] = forward_to_policy[i] * (float)sign *
                                   converted.wheel_policy_rad_s[i];
  }
  *target = converted;
  return HAL_OK;
}

HAL_StatusTypeDef PolicyObservation_NormalActionToTarget(
    const float raw_action[POLICY_ACTION_COUNT], PolicyMotorTarget *target)
{
  return PolicyObservation_ActionToTargetForMode(raw_action, 0U, target);
}

HAL_StatusTypeDef PolicyObservation_BuildIMU6(const PolicyFrameInput *input,
                                           float frame6[6])
{
  float result[6], norm_sq = 0.0f;
  uint32_t i;
  if (input == NULL || frame6 == NULL) return HAL_ERROR;
  for (i = 0U; i < 3U; ++i) {
    if (!policy_frame_finite(input->angular_rad_s[i]) ||
        !policy_frame_finite(input->gravity[i])) return HAL_ERROR;
    norm_sq += input->gravity[i] * input->gravity[i];
  }
  if (!policy_frame_finite(norm_sq) || norm_sq < 1.0e-12f) return HAL_ERROR;
  norm_sq = sqrtf(norm_sq);
  for (i = 0U; i < 3U; ++i) {
    result[i] = input->angular_rad_s[i] * 0.25f;
    result[3U + i] = input->gravity[i] / norm_sq;
  }
  memcpy(frame6, result, sizeof(result));
  return HAL_OK;
}

HAL_StatusTypeDef PolicyObservation_ReadIMU(PolicyFrameInput *input)
{
  IMUAttitudeSample attitude;
  float gyro[3], check[6];
  PolicyFrameInput candidate = {0};
  HAL_StatusTypeDef gyro_status, attitude_status;
  uint32_t primask;
  if (input == NULL) return HAL_ERROR;
  /* Prevent the producer task from updating between the two cached reads.
   * Each getter enforces its own validity and 10 ms freshness timeout.
   */
  primask = __get_PRIMASK();
  __disable_irq();
  gyro_status = IMUFrame_GetBodyGyro(gyro);
  attitude_status = IMUAttitude_GetState(&attitude);
  __set_PRIMASK(primask);
  if (gyro_status != HAL_OK || attitude_status != HAL_OK) return HAL_ERROR;
  memcpy(candidate.angular_rad_s, gyro, sizeof(gyro));
  memcpy(candidate.gravity, attitude.gravity, sizeof(candidate.gravity));
  if (PolicyObservation_BuildIMU6(&candidate, check) != HAL_OK) return HAL_ERROR;
  memcpy(input->angular_rad_s, candidate.angular_rad_s, sizeof(gyro));
  memcpy(input->gravity, candidate.gravity, sizeof(candidate.gravity));
  return HAL_OK;
}

HAL_StatusTypeDef PolicyObservation_PushFrame35(
    float observation[POLICY_OBS_DIM], const float frame35[POLICY_FRAME_DIM],
    uint8_t *initialized)
{
  float frame[POLICY_FRAME_DIM];
  uint32_t i;
  if (observation == NULL || frame35 == NULL || initialized == NULL) return HAL_ERROR;
  for (i = 0U; i < POLICY_FRAME_DIM; ++i) {
    if (!policy_frame_finite(frame35[i])) return HAL_ERROR;
  }
  memcpy(frame, frame35, sizeof(frame));
  if (!*initialized) {
    for (i = 0U; i < POLICY_HISTORY_COUNT; ++i) {
      memcpy(&observation[i * POLICY_FRAME_DIM], frame, sizeof(frame));
    }
  } else {
    memmove(observation, &observation[POLICY_FRAME_DIM],
            (POLICY_HISTORY_COUNT - 1U) * sizeof(frame));
    memcpy(&observation[(POLICY_HISTORY_COUNT - 1U) * POLICY_FRAME_DIM],
           frame, sizeof(frame));
  }
  *initialized = 1U;
  return HAL_OK;
}

void PolicyObservation_ResetFrame(PolicyFrameState *state)
{
  if (state != NULL) memset(state, 0, sizeof(*state));
}

HAL_StatusTypeDef PolicyObservation_BuildFrame35(
    PolicyFrameState *state, const PolicyFrameInput *input,
    float frame35[POLICY_FRAME_DIM])
{
  static const float hip_origin_m[POLICY_WHEEL_COUNT][3] = {
    {0.0f, +0.172f, -0.010f}, {0.0f, -0.172f, -0.010f}
  };
  float frame[POLICY_FRAME_DIM] = {0};
  float gravity[3];
  float ground_m[POLICY_WHEEL_COUNT] = {0};
  float vx_m_s[POLICY_WHEEL_COUNT];
  float projection;
  float plane_norm;
  float estimated_height_m;
  uint32_t i;
  uint32_t axis;

  if (state == NULL || input == NULL || frame35 == NULL) return HAL_ERROR;

  if (PolicyObservation_BuildIMU6(input, frame) != HAL_OK) return HAL_ERROR;
  memcpy(gravity, &frame[3], sizeof(gravity));
  frame[6] = input->cmd_vx_m_s;
  frame[7] = input->cmd_wz_rad_s;
  frame[8] = input->cmd_height_m * 100.0f;
  if (PolicyObservation_BuildMotor10(input, &frame[9]) != HAL_OK) return HAL_ERROR;
  for (i = 0U; i < POLICY_ACTION_COUNT; ++i) {
    frame[19U + i] = input->last_action[i];
  }
  /* frame[25..26] stay zero. */

  plane_norm = sqrtf(gravity[0] * gravity[0] + gravity[2] * gravity[2]);
  projection = -gravity[2] / (plane_norm > 0.1f ? plane_norm : 0.1f);
  for (i = 0U; i < POLICY_WHEEL_COUNT; ++i) {
    float point_rate_x = 0.0f;
    float rot_x;
    float spin;
    for (axis = 0U; axis < 3U; ++axis) {
      if (!policy_frame_finite(input->wheel_center_m[i][axis])) return HAL_ERROR;
      ground_m[i] += (input->wheel_center_m[i][axis] - hip_origin_m[i][axis])
                    * gravity[axis];
    }
    ground_m[i] += 0.04f;
    if (state->initialized) {
      if (!policy_frame_finite(state->previous_wheel_center_m[i][0])) return HAL_ERROR;
      point_rate_x = (input->wheel_center_m[i][0] -
                      state->previous_wheel_center_m[i][0]) / POLICY_FRAME_DT_S;
    }
    rot_x = input->angular_rad_s[1] * input->wheel_center_m[i][2] -
            input->angular_rad_s[2] * input->wheel_center_m[i][1];
    spin = (i == POLICY_WHEEL_LEFT ? -input->wheels.velocity_rad_s[i]
                                  : input->wheels.velocity_rad_s[i])
           + input->angular_rad_s[1];
    vx_m_s[i] = 0.04f * spin * projection - point_rate_x - rot_x;
  }
  estimated_height_m = 0.5f * (ground_m[0] + ground_m[1]);
  frame[27] = ground_m[0] * 100.0f;
  frame[28] = ground_m[1] * 100.0f;
  frame[29] = estimated_height_m * 100.0f;
  frame[30] = (input->cmd_height_m - estimated_height_m) * 100.0f;
  frame[31] = -(ground_m[0] - ground_m[1]) * 100.0f;
  frame[32] = (input->wheel_center_m[0][0] - input->wheel_center_m[1][0]) * 100.0f;
  frame[33] = -frame[32];
  frame[34] = 0.5f * (vx_m_s[0] + vx_m_s[1]);

  for (i = 0U; i < POLICY_FRAME_DIM; ++i) {
    if (!policy_frame_finite(frame[i])) return HAL_ERROR;
  }
  memcpy(frame35, frame, sizeof(frame));
  memcpy(state->previous_wheel_center_m, input->wheel_center_m,
         sizeof(state->previous_wheel_center_m));
  state->initialized = 1U;
  return HAL_OK;
}
