#include "imu_frame.h"
#include <math.h>
#include <stddef.h>

/* Optional rigid-body pitch trim in degrees (default 0.0f; adjustable live via SWD). */
volatile float imu_pitch_trim_deg = 0.0f;

HAL_StatusTypeDef IMUFrame_SensorToBody(const float sensor[3], float body[3])
{
  static float cached_deg = 0.0f;
  static float cached_cos = 1.0f;
  static float cached_sin = 0.0f;
  float trim_deg, bx, by, bz;
  if (sensor == NULL || body == NULL) return HAL_ERROR;
  /* Rotated -90 deg around +Z (bx = +sy, by = -sx, bz = +sz) so body +X matches the 6-bar leg model +X. */
  bx =  sensor[1];
  by = -sensor[0];
  bz =  sensor[2];
  trim_deg = imu_pitch_trim_deg;
  if (trim_deg > 5.0f) trim_deg = 5.0f;
  else if (trim_deg < -5.0f) trim_deg = -5.0f;
  if (trim_deg != cached_deg) {
    float rad = trim_deg * 0.01745329252f;
    cached_cos = cosf(rad);
    cached_sin = sinf(rad);
    cached_deg = trim_deg;
  }
  body[0] = cached_cos * bx - cached_sin * bz;
  body[1] = by;
  body[2] = cached_sin * bx + cached_cos * bz;
  return HAL_OK;
}

HAL_StatusTypeDef IMUFrame_GetBodyGyro(float body_rad_s[3])
{
  BMI088_GyroSample sensor;
  if (body_rad_s == NULL) return HAL_ERROR;
  if (BMI088_Gyro_GetState(&sensor) != HAL_OK) return HAL_ERROR;
  return IMUFrame_SensorToBody(sensor.rad_s, body_rad_s);
}

HAL_StatusTypeDef IMUFrame_GetBodyAccel(float body_m_s2[3])
{
  BMI088_AccelSample sensor;
  if (body_m_s2 == NULL) return HAL_ERROR;
  if (BMI088_Accel_GetState(&sensor) != HAL_OK) return HAL_ERROR;
  return IMUFrame_SensorToBody(sensor.m_s2, body_m_s2);
}
