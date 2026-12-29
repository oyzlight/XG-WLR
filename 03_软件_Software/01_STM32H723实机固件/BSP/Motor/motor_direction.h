#ifndef MOTOR_DIRECTION_H
#define MOTOR_DIRECTION_H

#include "dm_motor.h"

/* Software indices used by DM_MotorRegister(), not CAN bus numbers. */
typedef enum {
  MOTOR_LEFT_WHEEL = 1,
  MOTOR_LEFT_HIP_1 = 2,
  MOTOR_LEFT_HIP_2 = 3,
  MOTOR_RIGHT_WHEEL = 4,
  MOTOR_RIGHT_HIP_1 = 5,
  MOTOR_RIGHT_HIP_2 = 6
} MotorIndex;

/* +1: motor positive = logical positive; -1: opposite; 0: unverified. */
int8_t MotorDirection_GetSign(uint8_t index);

/* Convert logical velocity or torque to the motor's sign convention.
 * Position commands also need a separately measured mechanical zero:
 *   motor_position = motor_zero + sign * joint_position
 */
HAL_StatusTypeDef MotorDirection_ToMotor(uint8_t index, float logical_value,
                                        float *motor_value);

#endif
