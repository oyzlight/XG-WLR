#include "bmi088_gyro.h"
#include "spi.h"
#include <string.h>

#define GYRO_CHIP_ID_REG 0x00U
#define GYRO_CHIP_ID_VALUE 0x0FU
#define GYRO_RANGE_REG 0x0FU
#define GYRO_BANDWIDTH_REG 0x10U
#define GYRO_POWER_REG 0x11U
#define GYRO_RESET_REG 0x14U
#define GYRO_SPI_TIMEOUT_MS 2U

/* Stationary capture: 2026-11-29T19:28:56.123032+08:00, 300 samples / 30 s.
 * Apply once AFTER raw-to-rad/s conversion and BEFORE mounting rotation.
 * Valid for this sensor and calibration conditions; no auto-zero in motion.
 */
const float bmi088_gyro_bias_rad_s[3] = {
  +0.0035509367f, +0.0000745733f, +0.0009481200f
};

volatile uint8_t bmi088_gyro_chip_id;
volatile HAL_StatusTypeDef bmi088_gyro_init_status = HAL_ERROR;
volatile HAL_StatusTypeDef bmi088_gyro_last_status = HAL_ERROR;
volatile uint32_t bmi088_gyro_error_count;
static volatile BMI088_GyroSample gyro_state;
static uint8_t gyro_initialized;

static void publish(const BMI088_GyroSample *sample)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  gyro_state = *sample;
  __set_PRIMASK(primask);
}

static HAL_StatusTypeDef fail(HAL_StatusTypeDef status)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  gyro_state.valid = 0U;
  __set_PRIMASK(primask);
  bmi088_gyro_last_status = status;
  bmi088_gyro_error_count++;
  return status;
}

/* Gyroscope reads have NO accelerometer-style extra dummy byte. */
static HAL_StatusTypeDef read_registers(uint8_t reg, uint8_t *data, uint16_t count)
{
  uint8_t tx[9] = {0};
  uint8_t rx[9] = {0};
  HAL_StatusTypeDef status;
  if (data == NULL || count == 0U || count > 8U) return HAL_ERROR;
  tx[0] = reg | 0x80U;
  HAL_GPIO_WritePin(BMI088_GYRO_CS_GPIO_Port, BMI088_GYRO_CS_Pin, GPIO_PIN_RESET);
  status = HAL_SPI_TransmitReceive(&hspi2, tx, rx, count + 1U, GYRO_SPI_TIMEOUT_MS);
  HAL_GPIO_WritePin(BMI088_GYRO_CS_GPIO_Port, BMI088_GYRO_CS_Pin, GPIO_PIN_SET);
  if (status == HAL_OK) memcpy(data, &rx[1], count);
  return status;
}

static HAL_StatusTypeDef write_checked(uint8_t reg, uint8_t value, uint8_t mask)
{
  uint8_t tx[2] = {reg & 0x7FU, value};
  uint8_t rx[2] = {0};
  uint8_t actual;
  HAL_StatusTypeDef status;
  HAL_GPIO_WritePin(BMI088_GYRO_CS_GPIO_Port, BMI088_GYRO_CS_Pin, GPIO_PIN_RESET);
  status = HAL_SPI_TransmitReceive(&hspi2, tx, rx, 2U, GYRO_SPI_TIMEOUT_MS);
  HAL_GPIO_WritePin(BMI088_GYRO_CS_GPIO_Port, BMI088_GYRO_CS_Pin, GPIO_PIN_SET);
  if (status != HAL_OK) return status;
  HAL_Delay(reg == GYRO_RESET_REG ? 30U : 1U);
  if (reg == GYRO_RESET_REG) return HAL_OK;
  status = read_registers(reg, &actual, 1U);
  if (status != HAL_OK) return status;
  return (actual & mask) == (value & mask) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef BMI088_Gyro_Init(void)
{
  BMI088_GyroSample empty = {0};
  HAL_StatusTypeDef status;
  uint8_t id = 0U;
  gyro_initialized = 0U;
  bmi088_gyro_init_status = HAL_ERROR;
  bmi088_gyro_chip_id = 0U;
  publish(&empty);
  HAL_Delay(30U);
  status = read_registers(GYRO_CHIP_ID_REG, &id, 1U);
  if (status != HAL_OK) return fail(status);
  bmi088_gyro_chip_id = id;
  if (id != GYRO_CHIP_ID_VALUE) return fail(HAL_ERROR);
  status = write_checked(GYRO_RESET_REG, 0xB6U, 0U);
  if (status != HAL_OK) return fail(status);
  status = read_registers(GYRO_CHIP_ID_REG, &id, 1U);
  if (status != HAL_OK) return fail(status);
  bmi088_gyro_chip_id = id;
  if (id != GYRO_CHIP_ID_VALUE) return fail(HAL_ERROR);
  status = write_checked(GYRO_RANGE_REG, 0x00U, 0xFFU);
  if (status != HAL_OK) return fail(status);
  /* Bit 7 is read-only 1; 0x80 selects 2000 Hz ODR, 532 Hz filter BW (~0.6 ms delay). */
  status = write_checked(GYRO_BANDWIDTH_REG, 0x80U, 0x7FU);
  if (status != HAL_OK) return fail(status);
  status = write_checked(GYRO_POWER_REG, 0x00U, 0xFFU);
  if (status != HAL_OK) return fail(status);
  HAL_Delay(30U);
  gyro_initialized = 1U;
  bmi088_gyro_init_status = HAL_OK;
  bmi088_gyro_last_status = HAL_OK;
  return HAL_OK;
}

HAL_StatusTypeDef BMI088_Gyro_Decode(const uint8_t data[6], BMI088_GyroSample *sample)
{
  uint32_t i;
  if (data == NULL || sample == NULL) return HAL_ERROR;
  for (i = 0U; i < 3U; ++i) {
    uint16_t bits = (uint16_t)data[2U * i] | ((uint16_t)data[2U * i + 1U] << 8);
    /* Explicit sign extension avoids implementation-defined unsigned casts. */
    int32_t raw = bits >= 0x8000U ? (int32_t)bits - 65536L : (int32_t)bits;
    sample->raw[i] = (int16_t)raw;
    sample->rad_s[i] = (float)raw * BMI088_GYRO_RAD_PER_LSB;
  }
  return HAL_OK;
}

HAL_StatusTypeDef BMI088_Gyro_Read(BMI088_GyroSample *sample)
{
  uint8_t data[8];
  BMI088_GyroSample next = {0};
  HAL_StatusTypeDef status;
  if (sample == NULL) return HAL_ERROR;
  if (!gyro_initialized) return fail(HAL_ERROR);
  status = read_registers(GYRO_CHIP_ID_REG, data, 8U);
  if (status != HAL_OK) return fail(status);
  bmi088_gyro_chip_id = data[0];
  if (data[0] != GYRO_CHIP_ID_VALUE) return fail(HAL_ERROR);
  BMI088_Gyro_Decode(&data[2], &next);
  for (uint32_t axis = 0U; axis < 3U; ++axis) {
    next.rad_s[axis] -= bmi088_gyro_bias_rad_s[axis];
  }
  next.last_rx_ms = HAL_GetTick();
  next.rx_count = gyro_state.rx_count + 1U;
  next.valid = 1U;
  publish(&next);
  *sample = next;
  bmi088_gyro_last_status = HAL_OK;
  return HAL_OK;
}

HAL_StatusTypeDef BMI088_Gyro_GetState(BMI088_GyroSample *sample)
{
  uint32_t primask;
  if (sample == NULL) return HAL_ERROR;
  primask = __get_PRIMASK();
  __disable_irq();
  *sample = gyro_state;
  __set_PRIMASK(primask);
  return sample->valid && ((int32_t)(HAL_GetTick() - sample->last_rx_ms) <= (int32_t)BMI088_GYRO_MAX_AGE_MS)
         ? HAL_OK : HAL_ERROR;
}
