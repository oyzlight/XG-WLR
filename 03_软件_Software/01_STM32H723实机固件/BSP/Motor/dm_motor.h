#ifndef DM_MOTOR_H
#define DM_MOTOR_H

#include "fdcan.h"
#include <stdint.h>

#define DM_MOTOR_COUNT 6U
/* Motor IDs 1..6 are used as software indices; slot 0 is intentionally unused. */
#define DM_MOTOR_SLOT_COUNT (DM_MOTOR_COUNT + 1U)

/* Motor control CAN IDs; independent of software indices.
 *
 * [Mechanical Gear-Height Reminder / 实机前后髋齿轮高低提醒]
 * Real hardware forward convention (屏幕/前进正方向为前):
 *   - HIP_1 (Input_A, X_zero = +0.26261 rad): 前髋 = 矮齿轮 (内层 12.5 mm, 驱动内侧从动齿 -> 空心轴套 -> 短曲柄)
 *   - HIP_2 (Input_B, X_zero = -0.47976 rad): 后髋 = 高齿轮 (外层 21.4 mm 光滑圆柱加长齿, 驱动外侧从动齿 -> 大腿主连杆)
 * Note: In Robot_WLR_Final.SLDASM, the screen panel is drawn on the +X (tall-gear) side,
 * which is front/rear mirrored vs real assembly; always wire/calibrate by gear height:
 *   Front Hip = Short Gear (HIP_1 / Input_A), Rear Hip = Tall Gear (HIP_2 / Input_B).
 */
#define CAN_ID_LEFT_WHEEL   0x01U
#define CAN_ID_LEFT_HIP_1   0x02U
#define CAN_ID_LEFT_HIP_2   0x03U
#define CAN_ID_RIGHT_WHEEL  0x04U
#define CAN_ID_RIGHT_HIP_1  0x05U
#define CAN_ID_RIGHT_HIP_2  0x06U

typedef enum {
  DM_BUS_1 = 1,
  DM_BUS_2 = 2
} DM_Bus;

typedef enum {
  DM_MODEL_4310 = 0,
  DM_MODEL_H6215 = 1
} DM_Model;

typedef enum {
  DM_MODE_MIT = 1,
  DM_MODE_VELOCITY = 3
} DM_Mode;

typedef enum {
  DM_CAN_FRAME_CLASSIC = 0,
  DM_CAN_FRAME_FD = 1,
  DM_CAN_FRAME_FD_BRS = 2
} DM_CANFrameFormat;

typedef struct {
  DM_Bus bus;
  DM_Model model;
  DM_Mode mode;             /* Must match the mode saved in the motor. */
  uint16_t can_id;         /* ESC_ID: 1..0x7FE; velocity mode max 0x5FF. */
  uint16_t feedback_id;    /* MST_ID: feedback CAN identifier, 1..0x7FF. */
  float p_max;             /* PMAX, radians; use 0 for SDK model default. */
  float v_max;             /* VMAX, rad/s; use 0 for SDK model default. */
  float t_max;             /* TMAX, Nm; use 0 for SDK model default. */
} DM_MotorConfig;

typedef struct {
  float position_rad;
  float velocity_rad_s;
  float torque_nm;
  uint8_t error;
  uint8_t valid;
  uint32_t last_rx_ms;
  uint32_t rx_count;
} DM_MotorState;

/* Call before the scheduler starts. Does not enable any motor. */
HAL_StatusTypeDef DM_CAN_Init(void);
/* 0=1M/5M FD, 1=5M, 2=1M, 3-6=alternate 75% sample point timings. */
HAL_StatusTypeDef DM_CAN2_SetBaudMode(uint8_t mode);
HAL_StatusTypeDef DM_MotorAll_Init(void);

/* Register before DM_CAN_Init, after confirming ESC_ID/MST_ID and motor mode. */
HAL_StatusTypeDef DM_MotorRegister(uint8_t index, const DM_MotorConfig *config);
HAL_StatusTypeDef DM_MotorGetState(uint8_t index, DM_MotorState *state);

/* Read-only feedback request: CAN 0x7FF, payload ID_L,ID_H,0xCC,0,0,0,0,0.
 * Does not enable or command motion; HAL_OK means queued, check rx_count/age.
 */
HAL_StatusTypeDef DM_MotorRequestFeedback(uint8_t index);
/* Read-only parameter diagnostics. Slots correspond to RID:
 * 7 MST_ID, 8 ESC_ID, 9 TIMEOUT, 10 MODE, 14 SW_VER, 36 SUB_VER,
 * 21 PMAX, 22 VMAX, 23 TMAX, 55 legacy position / newer direction (firmware dependent).
 * The last four are raw IEEE754 float bits, first six uint32 values.
 */
#define DM_DIAGNOSTIC_REG_COUNT 10U
typedef struct {
  uint32_t value[DM_DIAGNOSTIC_REG_COUNT];
  uint32_t last_rx_ms[DM_DIAGNOSTIC_REG_COUNT];
  uint32_t rx_count[DM_DIAGNOSTIC_REG_COUNT];
  uint32_t valid_mask;
} DM_MotorDiagnostic;
typedef struct {
  uint32_t value[3], last_rx_ms[3], rx_count[3], valid_mask;
} DM_MotorKinematicsDiagnostic;
extern volatile DM_MotorKinematicsDiagnostic dm_motor_kinematics[DM_MOTOR_SLOT_COUNT];
extern volatile DM_MotorDiagnostic dm_motor_diagnostic[DM_MOTOR_SLOT_COUNT];
HAL_StatusTypeDef DM_MotorReadRegister(uint8_t index, uint8_t rid);
/* Mode register writes must be made while disabled and verified by readback. */
HAL_StatusTypeDef DM_MotorWriteControlMode(uint8_t index, DM_Mode mode);
HAL_StatusTypeDef DM_MotorSaveControlMode(uint8_t index);
extern volatile uint32_t dm_motor_save_ack_count[DM_MOTOR_SLOT_COUNT];
HAL_StatusTypeDef DM_MotorEnable(uint8_t index);
HAL_StatusTypeDef DM_MotorDisable(uint8_t index);
/* Explicit calibration write (0xFE). Requires a fresh disabled DM4310
 * in MIT mode. Replaces the motor encoder zero; caller verifies readback.
 */
HAL_StatusTypeDef DM_MotorSaveZero(uint8_t index);
HAL_StatusTypeDef DM_MotorReadCanBaud(uint8_t index,
                                      DM_CANFrameFormat frame_format);
/* Write and save the CAN baud-rate register (0x23). Codes 0..9 follow the DM
 * manual; code 4 selects 1 Mbit/s. The motor must be disabled before this call. */
HAL_StatusTypeDef DM_MotorSetCanBaud(uint8_t index, uint32_t baud_code,
                                     DM_CANFrameFormat frame_format);
HAL_StatusTypeDef DM_MotorWriteCanBaud(uint8_t index, uint32_t baud_code,
                                       DM_CANFrameFormat frame_format);
HAL_StatusTypeDef DM_MotorSaveCanBaud(uint8_t index,
                                      DM_CANFrameFormat frame_format);
HAL_StatusTypeDef DM_MotorSendMIT(uint8_t index, float position_rad,
                                 float velocity_rad_s, float kp, float kd,
                                 float torque_nm);
HAL_StatusTypeDef DM_MotorSendVelocity(uint8_t index, float velocity_rad_s);

#endif

/* Explicit maintenance operation: only disabled L2, ratio 10. */
HAL_StatusTypeDef DM_MotorCorrectL2GearRatio(void);
