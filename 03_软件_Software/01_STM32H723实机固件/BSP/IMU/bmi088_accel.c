#include "bmi088_accel.h"
#include "spi.h"
#include <string.h>

#define ACC_ID_REG 0x00U
#define ACC_ID_VALUE 0x1EU
#define ACC_DATA_REG 0x12U
#define ACC_CONF_REG 0x40U
#define ACC_RANGE_REG 0x41U
#define ACC_POWER_CONF_REG 0x7CU
#define ACC_POWER_CTRL_REG 0x7DU
#define ACC_RESET_REG 0x7EU
#define ACC_SPI_TIMEOUT_MS 2U

volatile uint8_t bmi088_accel_chip_id;
volatile HAL_StatusTypeDef bmi088_accel_init_status = HAL_ERROR;
volatile HAL_StatusTypeDef bmi088_accel_last_status = HAL_ERROR;
volatile uint32_t bmi088_accel_error_count;
static volatile BMI088_AccelSample accel_state;
static uint8_t accel_initialized;

static void publish(const BMI088_AccelSample *sample)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  accel_state = *sample;
  __set_PRIMASK(primask);
}

static HAL_StatusTypeDef fail(HAL_StatusTypeDef status)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  accel_state.valid = 0U;
  __set_PRIMASK(primask);
  bmi088_accel_last_status = status;
  bmi088_accel_error_count++;
  return status;
}

/* Address byte, one dummy byte, then count data bytes (unlike the gyro). */
static HAL_StatusTypeDef read_registers(uint8_t reg, uint8_t *data, uint16_t count)
{
  uint8_t tx[8] = {0};
  uint8_t rx[8] = {0};
  HAL_StatusTypeDef status;
  if (data == NULL || count == 0U || count > 6U) return HAL_ERROR;
  tx[0] = reg | 0x80U;
  HAL_GPIO_WritePin(BMI088_ACC_CS_GPIO_Port, BMI088_ACC_CS_Pin, GPIO_PIN_RESET);
  status = HAL_SPI_TransmitReceive(&hspi2, tx, rx, count + 2U, ACC_SPI_TIMEOUT_MS);
  HAL_GPIO_WritePin(BMI088_ACC_CS_GPIO_Port, BMI088_ACC_CS_Pin, GPIO_PIN_SET);
  if (status == HAL_OK) memcpy(data, &rx[2], count);
  return status;
}

static HAL_StatusTypeDef write_checked(uint8_t reg, uint8_t value, uint8_t mask)
{
  uint8_t tx[2] = {reg & 0x7FU, value};
  uint8_t rx[2] = {0};
  uint8_t actual;
  HAL_StatusTypeDef status;
  HAL_GPIO_WritePin(BMI088_ACC_CS_GPIO_Port, BMI088_ACC_CS_Pin, GPIO_PIN_RESET);
  status = HAL_SPI_TransmitReceive(&hspi2, tx, rx, 2U, ACC_SPI_TIMEOUT_MS);
  HAL_GPIO_WritePin(BMI088_ACC_CS_GPIO_Port, BMI088_ACC_CS_Pin, GPIO_PIN_SET);
  if (status != HAL_OK) return status;
  /* Exceeds reset (1 ms), register and power-mode transition delays. */
  HAL_Delay(5U);
  if (reg == ACC_RESET_REG) return HAL_OK;
  status = read_registers(reg, &actual, 1U);
  if (status != HAL_OK) return status;
  return (actual & mask) == (value & mask) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef BMI088_Accel_Init(void)
{
  BMI088_AccelSample empty = {0};
  uint8_t id = 0U;
  uint8_t error;
  HAL_StatusTypeDef status;
  accel_initialized = 0U;
  bmi088_accel_chip_id = 0U;
  bmi088_accel_init_status = HAL_ERROR;
  publish(&empty);
  HAL_Delay(10U);
  /* Initial CS rising edge selects SPI; discard the first read result. */
  status = read_registers(ACC_ID_REG, &id, 1U);
  if (status != HAL_OK) return fail(status);
  HAL_Delay(1U);
  status = read_registers(ACC_ID_REG, &id, 1U);
  if (status != HAL_OK) return fail(status);
  bmi088_accel_chip_id = id;
  if (id != ACC_ID_VALUE) return fail(HAL_ERROR);
  status = write_checked(ACC_RESET_REG, 0xB6U, 0U);
  if (status != HAL_OK) return fail(status);
  /* Reset returns accel to I2C; select SPI again and discard that result. */
  status = read_registers(ACC_ID_REG, &id, 1U);
  if (status != HAL_OK) return fail(status);
  HAL_Delay(1U);
  status = read_registers(ACC_ID_REG, &id, 1U);
  if (status != HAL_OK) return fail(status);
  bmi088_accel_chip_id = id;
  if (id != ACC_ID_VALUE) return fail(HAL_ERROR);

  status = write_checked(ACC_POWER_CONF_REG, 0x00U, 0xFFU);
  if (status != HAL_OK) return fail(status);
  status = write_checked(ACC_POWER_CTRL_REG, 0x04U, 0x04U);
  if (status != HAL_OK) return fail(status);
  status = write_checked(ACC_CONF_REG, 0xACU, 0x7FU); /* Normal BWP, 1600 Hz. */
  if (status != HAL_OK) return fail(status);
  status = write_checked(ACC_RANGE_REG, 0x01U, 0x03U); /* +/-6g. */
  if (status != HAL_OK) return fail(status);
  HAL_Delay(50U);
  status = read_registers(0x02U, &error, 1U);
  if (status != HAL_OK) return fail(status);
  if ((error & 0x05U) != 0U) return fail(HAL_ERROR);
  accel_initialized = 1U;
  bmi088_accel_init_status = HAL_OK;
  bmi088_accel_last_status = HAL_OK;
  return HAL_OK;
}

HAL_StatusTypeDef BMI088_Accel_Decode(const uint8_t data[6], BMI088_AccelSample *sample)
{
  uint32_t axis;
  if (data == NULL || sample == NULL) return HAL_ERROR;
  for (axis = 0U; axis < 3U; ++axis) {
    uint16_t bits = (uint16_t)data[axis * 2U] | ((uint16_t)data[axis * 2U + 1U] << 8);
    int32_t raw = bits >= 0x8000U ? (int32_t)bits - 65536L : (int32_t)bits;
    sample->raw[axis] = (int16_t)raw;
    sample->m_s2[axis] = (float)raw * BMI088_ACCEL_M_S2_PER_LSB;
  }
  return HAL_OK;
}

HAL_StatusTypeDef BMI088_Accel_Read(BMI088_AccelSample *sample)
{
  uint8_t health[4];
  uint8_t data[6];
  BMI088_AccelSample next = {0};
  HAL_StatusTypeDef status;
  if (sample == NULL) return HAL_ERROR;
  if (!accel_initialized) return fail(HAL_ERROR);
  status = read_registers(ACC_ID_REG, health, 4U);
  if (status != HAL_OK) return fail(status);
  bmi088_accel_chip_id = health[0];
  if (health[0] != ACC_ID_VALUE || (health[2] & 0x05U) != 0U) return fail(HAL_ERROR);
  status = read_registers(ACC_DATA_REG, data, 6U);
  if (status != HAL_OK) return fail(status);
  BMI088_Accel_Decode(data, &next);
  next.last_rx_ms = HAL_GetTick();
  next.rx_count = accel_state.rx_count + 1U;
  next.valid = 1U;
  publish(&next);
  *sample = next;
  bmi088_accel_last_status = HAL_OK;
  return HAL_OK;
}

HAL_StatusTypeDef BMI088_Accel_GetState(BMI088_AccelSample *sample)
{
  uint32_t primask;
  if (sample == NULL) return HAL_ERROR;
  primask = __get_PRIMASK();
  __disable_irq();
  *sample = accel_state;
  __set_PRIMASK(primask);
  return sample->valid && ((int32_t)(HAL_GetTick() - sample->last_rx_ms) <= (int32_t)BMI088_ACCEL_MAX_AGE_MS)
         ? HAL_OK : HAL_ERROR;
}
