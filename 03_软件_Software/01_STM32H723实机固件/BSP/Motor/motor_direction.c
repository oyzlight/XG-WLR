#include "motor_direction.h"
#include <stddef.h>

/* Fill each sign after testing that motor by itself.
 * +1: positive motor command gives the desired positive joint/wheel motion.
 * -1: positive motor command gives the opposite motion.
 *  0: direction unknown; MotorDirection_ToMotor() rejects its use.
 *
 * Joint positive directions must be defined mechanically before testing.
 * For both wheels, logical positive means driving the robot forward.
 *
 * [实机前后髋齿轮高低提醒]
 *   - MOTOR_LEFT_HIP_1 / MOTOR_RIGHT_HIP_1 (Input_A): 前髋，装【矮齿轮】(内层 12.5 mm 主动齿)
 *   - MOTOR_LEFT_HIP_2 / MOTOR_RIGHT_HIP_2 (Input_B): 后髋，装【高齿轮】(外层 21.4 mm 光滑圆柱加长齿)
 * 若机械装成了「前高后矮」（与 CAD 面板同向），无需拆改结构，只需在此处与
 * policy_observation.c 中对应调整电机索引/方向及 IMU 前向定义即可。
 */
static const int8_t motor_sign[DM_MOTOR_SLOT_COUNT] = {
  [MOTOR_LEFT_WHEEL]  = 1,  /* DMH6215, CAN2, CAN ID 0x04 (new left, +fwd = old -fwd) */
  [MOTOR_LEFT_HIP_1]  = -1, /* DM4310,  CAN2, CAN ID 0x05 (左前髋 - 矮齿轮 Input_A) */
  [MOTOR_LEFT_HIP_2]  = -1, /* DM4310,  CAN2, CAN ID 0x06 (左后髋 - 高齿轮 Input_B) */
  [MOTOR_RIGHT_WHEEL] = -1, /* DMH6215, CAN1, CAN ID 0x01 (new right, +fwd = old -fwd) */
  [MOTOR_RIGHT_HIP_1] = 1,  /* DM4310,  CAN1, CAN ID 0x02 (右前髋 - 矮齿轮 Input_A) */
  [MOTOR_RIGHT_HIP_2] = 1   /* DM4310,  CAN1, CAN ID 0x03 (右后髋 - 高齿轮 Input_B) */
};

int8_t MotorDirection_GetSign(uint8_t index)
{
  if (index == 0U || index >= DM_MOTOR_SLOT_COUNT) return 0;
  return motor_sign[index];
}

HAL_StatusTypeDef MotorDirection_ToMotor(uint8_t index, float logical_value,
                                        float *motor_value)
{
  int8_t sign = MotorDirection_GetSign(index);
  if (motor_value == NULL || (sign != 1 && sign != -1)) return HAL_ERROR;
  *motor_value = (float)sign * logical_value;
  return HAL_OK;
}
