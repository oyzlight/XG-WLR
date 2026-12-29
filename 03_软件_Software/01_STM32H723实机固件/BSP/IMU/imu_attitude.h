#ifndef IMU_ATTITUDE_H
#define IMU_ATTITUDE_H

#include "main.h"

/* Full-vector Mahony gains (not the "twoKp/twoKi" naming convention).
 * Initial tuning values, not verified dynamic-control gains.
 * Kp [1/s]: tilt correction; Ki [1/s^2]: residual gyro bias integration.
 */
#define IMU_ATTITUDE_DEFAULT_KP 1.0f
#define IMU_ATTITUDE_DEFAULT_KI 0.0f
#define IMU_ATTITUDE_G_M_S2 9.80665f
#define IMU_ATTITUDE_ACCEL_FULL_TRUST_G 0.10f
#define IMU_ATTITUDE_ACCEL_REJECT_G 0.25f
#define IMU_ATTITUDE_INTEGRAL_LIMIT_RAD_S 0.05f
#define IMU_ATTITUDE_MAX_DT_S 0.020f
#define IMU_ATTITUDE_MAX_AGE_MS 10U

typedef struct {
  /* Unit Hamilton quaternion [w,x,y,z], BODY -> WORLD, right-handed.
   * Body: X forward, Y left, Z up. World gravity direction: [0,0,-1].
   * Initial tilt comes from acceleration; initial Euler yaw is zero.
   * With no magnetometer, absolute heading is not observable.
   */
  float quaternion[4];
  float gravity[3];             /* R(q)^T * [0,0,-1], unitless, BODY frame. */
  float accel_weight;           /* 0..1 correction weight from norm check. */
  float accel_norm_m_s2;
  float dt_s;
  uint32_t last_rx_ms;
  uint32_t update_count;
  uint8_t valid;
} IMUAttitudeSample;

/* Tunable via debugger or rebuilt defaults. Use one writer, between updates.
 * Both must be finite and in [0,20]. Ki=0 clears the extra integral correction;
 * the separately calibrated sensor-frame gyro bias remains active.
 */
extern volatile float imu_attitude_kp;
extern volatile float imu_attitude_ki;
extern volatile uint32_t imu_attitude_error_count;
extern volatile uint32_t imu_attitude_accel_reject_count;

/* One owner: MotorStateTask. Reset on startup, not once per control cycle. */
void IMUAttitude_Init(void);
void IMUAttitude_Invalidate(void);

/* Input is already in BODY axes: bias-corrected rad/s and specific force m/s^2.
 * Uses actual sample interval dt_s, accepts 0 < dt_s <= MAX_DT_S.
 * After initialization, unreliable acceleration skips accel correction while
 * gyro propagation continues. Norm checks cannot reject every linear motion.
 * Bad gyro/time/data invalidates the estimate; the next trusted accel sample
 * initializes tilt again. No extra mounting rotation or obs scaling here.
 */
HAL_StatusTypeDef IMUAttitude_Update(const float gyro_body[3],
                                   const float accel_body[3], float dt_s);

/* Atomic cached snapshot; HAL_ERROR if invalid/stale. Fills non-NULL output
 * even on HAL_ERROR for diagnostics. Readers must check the return value.
 */
HAL_StatusTypeDef IMUAttitude_GetState(IMUAttitudeSample *sample);

#endif /* IMU_ATTITUDE_H */
