#ifndef IMU_FRAME_H
#define IMU_FRAME_H

#include "bmi088_gyro.h"
#include "bmi088_accel.h"

/* Confirmed mounting aligned to 6-bar leg model +X (180 deg around +Z from old frame):
 * component side UP; USB side RIGHT (-Y); power side FRONT (+X).
 * Sensor +X = body -Y, sensor +Y = body +X, sensor +Z = body +Z.
 * Body/simulation axes: X forward, Y left, Z up (right-handed).
 * Rotation R_body_sensor = {{0,1,0}, {-1,0,0}, {0,0,1}}.
 */

/* Pure rotation; works for gyro, acceleration, or a sensor-frame gravity
 * vector. Does NOT create a gravity estimate from raw accelerometer data.
 * Units and magnitude are preserved. In-place use is allowed.
 */
/* Tunable rigid-body pitch equilibrium trim in degrees (clamped to +/-5 deg).
 * Positive value shifts reported body pitch forward (+pitch), compensating a
 * rearward static CoM/equilibrium tilt so natural balance reads 0 deg.
 */
extern volatile float imu_pitch_trim_deg;

HAL_StatusTypeDef IMUFrame_SensorToBody(const float sensor[3], float body[3]);

/* Fresh cached, bias-corrected gyro in BODY coordinates, rad/s.
 * No SPI operation or additional bias subtraction / observation scaling.
 * Output is unchanged on invalid/stale data or a NULL output.
 */
HAL_StatusTypeDef IMUFrame_GetBodyGyro(float body_rad_s[3]);

/* Fresh specific force in BODY/simulation axes, m/s^2.
 * Upright and stationary: approximately {0,0,+9.80665}; not projected gravity.
 * No subtraction of gravity or accelerometer bias, and no observation scaling.
 * Output is unchanged on invalid/stale data or a NULL output.
 */
HAL_StatusTypeDef IMUFrame_GetBodyAccel(float body_m_s2[3]);

#endif /* IMU_FRAME_H */
