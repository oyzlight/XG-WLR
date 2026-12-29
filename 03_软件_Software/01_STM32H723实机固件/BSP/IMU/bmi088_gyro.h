#ifndef BMI088_GYRO_H
#define BMI088_GYRO_H

#include "main.h"

/* Fixed configuration, verified by register readback during Init. */
#define BMI088_GYRO_RANGE_DPS 2000.0f
#define BMI088_GYRO_RAD_PER_LSB (2000.0f / 32768.0f * 0.0174532925199433f)
#define BMI088_GYRO_MAX_AGE_MS 10U

typedef struct {
  int16_t raw[3];
  /* SENSOR axes, rad/s. Read/GetState subtract the measured stationary bias.
   * No mounting rotation or observation scaling. raw[] stays unchanged.
   */
  float rad_s[3];
  uint32_t last_rx_ms;
  uint32_t rx_count;
  uint8_t valid;
} BMI088_GyroSample;

/* Stationary bias in SENSOR coordinates, rad/s; stored in firmware Flash. */
extern const float bmi088_gyro_bias_rad_s[3];
extern volatile uint8_t bmi088_gyro_chip_id;
extern volatile HAL_StatusTypeDef bmi088_gyro_init_status;
extern volatile HAL_StatusTypeDef bmi088_gyro_last_status;
extern volatile uint32_t bmi088_gyro_error_count;

/* Call once after MX_SPI2_Init(), before the scheduler (uses HAL_Delay).
 * Mode 3 SPI; +/-2000 deg/s, 1000 Hz ODR, 116 Hz hardware filter bandwidth.
 * This driver does not operate the board heater or configure the accelerometer.
 */
HAL_StatusTypeDef BMI088_Gyro_Init(void);

/* Poll from ONE task (currently MotorStateTask, 500 Hz), not an interrupt.
 * An ID+rate burst is checked before publishing a sample. On error, output is
 * unchanged and cached sample becomes invalid. Init and Read are not reentrant.
 */
HAL_StatusTypeDef BMI088_Gyro_Read(BMI088_GyroSample *sample);

/* Consistent cached snapshot for consumers. HAL_ERROR for invalid/stale data;
 * no SPI transaction. *sample is still filled to expose age/count for debugging.
 */
HAL_StatusTypeDef BMI088_Gyro_GetState(BMI088_GyroSample *sample);

/* Decode six little-endian rate bytes at gyro registers 0x02..0x07.
 * Pure unit conversion, without bias correction. Read() applies bias once.
 */
HAL_StatusTypeDef BMI088_Gyro_Decode(const uint8_t data[6], BMI088_GyroSample *sample);

#endif /* BMI088_GYRO_H */
