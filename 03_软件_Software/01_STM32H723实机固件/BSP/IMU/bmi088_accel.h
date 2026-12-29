#ifndef BMI088_ACCEL_H
#define BMI088_ACCEL_H

#include "main.h"

/* Fixed +/-6g configuration, verified through register readback. */
#define BMI088_ACCEL_G_M_S2 9.80665f
#define BMI088_ACCEL_M_S2_PER_LSB (6.0f * BMI088_ACCEL_G_M_S2 / 32768.0f)
#define BMI088_ACCEL_MAX_AGE_MS 10U

typedef struct {
  int16_t raw[3];
  /* SENSOR-frame specific force, m/s^2. Includes the static gravity response.
   * Not a gravity estimate; no zero subtraction, mounting rotation or scaling.
   */
  float m_s2[3];
  uint32_t last_rx_ms;
  uint32_t rx_count;
  uint8_t valid;
} BMI088_AccelSample;

extern volatile uint8_t bmi088_accel_chip_id;
extern volatile HAL_StatusTypeDef bmi088_accel_init_status;
extern volatile HAL_StatusTypeDef bmi088_accel_last_status;
extern volatile uint32_t bmi088_accel_error_count;

/* Call once after MX_SPI2_Init(), before scheduler start (uses HAL_Delay).
 * Activates accel SPI mode, resets, enables measurement, then configures
 * +/-6g, 800 Hz ODR, normal bandwidth. Does not touch the gyro or heater.
 */
HAL_StatusTypeDef BMI088_Accel_Init(void);

/* Poll from the same single SPI owner as the gyro (MotorStateTask, 500 Hz).
 * Checks ID/error register and handles the extra SPI dummy byte.
 * Error leaves *sample unchanged and invalidates cached data. Not reentrant.
 */
HAL_StatusTypeDef BMI088_Accel_Read(BMI088_AccelSample *sample);

/* Atomic cached snapshot, without SPI; returns HAL_ERROR if invalid/stale.
 * Always fills *sample when non-NULL, including timestamps for diagnostics.
 */
HAL_StatusTypeDef BMI088_Accel_GetState(BMI088_AccelSample *sample);

/* Pure little-endian signed decode of registers 0x12..0x17 to m/s^2. */
HAL_StatusTypeDef BMI088_Accel_Decode(const uint8_t data[6], BMI088_AccelSample *sample);

#endif /* BMI088_ACCEL_H */
