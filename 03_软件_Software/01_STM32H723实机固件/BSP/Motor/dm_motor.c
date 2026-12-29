#include "dm_motor.h"
#include <string.h>

/* Protocol reference: DMTool parameter protocol. CAN2 tries both documented
 * interpretations of the motor's displayed 5 Mbps rate. */

typedef struct {
  DM_MotorConfig config;
  volatile DM_MotorState state;
  uint8_t registered;
} DM_MotorEntry;

static DM_MotorEntry motors[DM_MOTOR_SLOT_COUNT];
static uint8_t can_started;
volatile DM_MotorKinematicsDiagnostic dm_motor_kinematics[DM_MOTOR_SLOT_COUNT];
volatile DM_MotorDiagnostic dm_motor_diagnostic[DM_MOTOR_SLOT_COUNT];
volatile uint32_t dm_motor_save_ack_count[DM_MOTOR_SLOT_COUNT];
static const uint8_t diagnostic_rid[DM_DIAGNOSTIC_REG_COUNT] =
    {7U,8U,9U,10U,14U,36U,21U,22U,23U,55U};
/* Raw CAN1 receive diagnostics, including frames that match no motor. */
volatile uint32_t dm_can1_rx_total;
volatile uint32_t dm_can1_last_rx_id;
volatile uint32_t dm_can1_last_rx_dlc;
volatile uint32_t dm_can1_last_rx_data0;
volatile uint32_t dm_can2_rx_total;
volatile uint32_t dm_can2_last_rx_id;
volatile uint32_t dm_can2_last_rx_dlc;
volatile uint32_t dm_can2_last_rx_data0;
volatile uint8_t dm_can_baud_read_valid;
volatile uint32_t dm_can_baud_read_code;
volatile uint16_t dm_can_baud_read_can_id;
volatile uint32_t dm_can_baud_last_response_id;
volatile uint8_t dm_can_baud_last_response[8];
/* Read-only protection register snapshot: RIDs {0=UV, 1=KT, 2=OT, 3=OC, 23=TMAX}. */
volatile uint32_t dm_motor_prot_val[DM_MOTOR_SLOT_COUNT][5];
volatile uint32_t dm_motor_prot_mask[DM_MOTOR_SLOT_COUNT];

static FDCAN_HandleTypeDef *bus_handle(DM_Bus bus)
{
  if (bus == DM_BUS_1) return &hfdcan1;
  if (bus == DM_BUS_2) return &hfdcan2;
  return NULL;
}

static float model_vmax(DM_Model model)
{
  return (model == DM_MODEL_4310) ? 30.0f : 45.0f;
}

static float model_tmax(DM_Model model)
{
  return 10.0f;
}

static uint8_t in_range(float value, float minimum, float maximum)
{
  /* The comparison also rejects NaN. */
  return (value >= minimum) && (value <= maximum);
}

static uint32_t float_to_uint(float value, float minimum, float maximum,
                              uint8_t bits)
{
  return (uint32_t)(((value - minimum) * (float)((1UL << bits) - 1UL)) /
                    (maximum - minimum));
}

static float uint_to_float(uint32_t value, float minimum, float maximum,
                           uint8_t bits)
{
  return minimum + (float)value * (maximum - minimum) /
                   (float)((1UL << bits) - 1UL);
}

static HAL_StatusTypeDef send_frame_length(uint8_t index, uint16_t std_id,
                                       const uint8_t data[8],
                                       DM_CANFrameFormat frame_format, uint32_t dlc)
{
  FDCAN_TxHeaderTypeDef header;
  FDCAN_HandleTypeDef *hfdcan;

  if (index == 0U || index >= DM_MOTOR_SLOT_COUNT ||
      frame_format > DM_CAN_FRAME_FD_BRS ||
      !motors[index].registered || !can_started)
    return HAL_ERROR;
  hfdcan = bus_handle(motors[index].config.bus);
  if (hfdcan == NULL || HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U)
    return HAL_BUSY;

  memset(&header, 0, sizeof(header));
  header.Identifier = std_id;
  header.IdType = FDCAN_STANDARD_ID;
  header.TxFrameType = FDCAN_DATA_FRAME;
  header.DataLength = dlc;
  header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  header.BitRateSwitch = (frame_format == DM_CAN_FRAME_FD_BRS) ?
                         FDCAN_BRS_ON : FDCAN_BRS_OFF;
  header.FDFormat = (frame_format == DM_CAN_FRAME_CLASSIC) ?
                    FDCAN_CLASSIC_CAN : FDCAN_FD_CAN;
  header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  header.MessageMarker = 0U;
  return HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &header, (uint8_t *)data);
}

static HAL_StatusTypeDef send_frame_ex(uint8_t index, uint16_t std_id,
                                       const uint8_t data[8],
                                       DM_CANFrameFormat frame_format)
{
  return send_frame_length(index, std_id, data, frame_format, FDCAN_DLC_BYTES_8);
}

static HAL_StatusTypeDef send_frame(uint8_t index, uint16_t std_id,
                                    const uint8_t data[8])
{
  return send_frame_ex(index, std_id, data, DM_CAN_FRAME_CLASSIC);
}

HAL_StatusTypeDef DM_MotorRegister(uint8_t index, const DM_MotorConfig *config)
{
  DM_MotorConfig copy;
  uint8_t i;

  if (config == NULL || index == 0U || index >= DM_MOTOR_SLOT_COUNT || can_started ||
      motors[index].registered ||
      bus_handle(config->bus) == NULL ||
      (config->model != DM_MODEL_4310 && config->model != DM_MODEL_H6215) ||
      (config->mode != DM_MODE_MIT && config->mode != DM_MODE_VELOCITY) ||
      config->can_id == 0U || config->can_id >= 0x7FFU ||
      (config->mode == DM_MODE_VELOCITY && config->can_id > 0x5FFU) ||
      config->feedback_id == 0U || config->feedback_id > 0x7FFU ||
      !in_range(config->p_max, 0.0f, 1000.0f) ||
      !in_range(config->v_max, 0.0f, 1000.0f) ||
      !in_range(config->t_max, 0.0f, 1000.0f))
    return HAL_ERROR;

  for (i = 1U; i < DM_MOTOR_SLOT_COUNT; ++i) {
    if (motors[i].registered && motors[i].config.bus == config->bus &&
        (motors[i].config.can_id == config->can_id ||
         motors[i].config.feedback_id == config->feedback_id))
      return HAL_ERROR;
  }

  copy = *config;
  if (copy.p_max == 0.0f) copy.p_max = 12.5f;
  if (copy.v_max == 0.0f) copy.v_max = model_vmax(copy.model);
  if (copy.t_max == 0.0f) copy.t_max = model_tmax(copy.model);
  motors[index].config = copy;
  memset((void *)&motors[index].state, 0, sizeof(motors[index].state));
  motors[index].registered = 1U;
  return HAL_OK;
}

static HAL_StatusTypeDef start_bus(FDCAN_HandleTypeDef *hfdcan)
{
  FDCAN_FilterTypeDef filter;
  memset(&filter, 0, sizeof(filter));
  filter.IdType = FDCAN_STANDARD_ID;
  filter.FilterIndex = 0U;
  filter.FilterType = FDCAN_FILTER_MASK;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID1 = 0U;
  filter.FilterID2 = 0U; /* Accept all standard IDs; software selects registered motors. */

  if (HAL_FDCAN_ConfigFilter(hfdcan, &filter) != HAL_OK ||
      HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_REJECT, FDCAN_REJECT,
                                   FDCAN_REJECT_REMOTE,
                                   FDCAN_REJECT_REMOTE) != HAL_OK ||
      HAL_FDCAN_ActivateNotification(hfdcan,
                                      FDCAN_IT_RX_FIFO0_NEW_MESSAGE,
                                      0U) != HAL_OK ||
      HAL_FDCAN_Start(hfdcan) != HAL_OK)
    return HAL_ERROR;
  return HAL_OK;
}

HAL_StatusTypeDef DM_CAN_Init(void)
{
  if (can_started) return HAL_OK;
  if (start_bus(&hfdcan1) != HAL_OK || start_bus(&hfdcan2) != HAL_OK)
    return HAL_ERROR;
  can_started = 1U;
  return HAL_OK;
}

HAL_StatusTypeDef DM_CAN2_SetBaudMode(uint8_t mode)
{
  if (!can_started || mode > 7U || HAL_FDCAN_DeInit(&hfdcan2) != HAL_OK)
    return HAL_ERROR;

  if (mode == 0U || mode == 7U) {
    /* 80 MHz / (5 * 16 tq) = 1 Mbps, 75% sample point. */
    hfdcan2.Init.NominalPrescaler = 5U;
    hfdcan2.Init.NominalTimeSeg1 = 11U;
    hfdcan2.Init.NominalTimeSeg2 = 4U;
  } else if (mode == 1U) {
    hfdcan2.Init.NominalPrescaler = 1U;
    hfdcan2.Init.NominalTimeSeg1 = 13U;
    hfdcan2.Init.NominalTimeSeg2 = 2U;
  } else if (mode == 4U) {
    /* 80 MHz / (2 * 8 tq) = 5 Mbit/s, 75% sample point. */
    hfdcan2.Init.NominalPrescaler = 2U;
    hfdcan2.Init.NominalTimeSeg1 = 5U;
    hfdcan2.Init.NominalTimeSeg2 = 2U;
  } else if (mode == 5U) {
    /* Same rate and sample point with finer timing resolution. */
    hfdcan2.Init.NominalPrescaler = 1U;
    hfdcan2.Init.NominalTimeSeg1 = 11U;
    hfdcan2.Init.NominalTimeSeg2 = 4U;
  } else {
    hfdcan2.Init.NominalPrescaler = 4U;
    hfdcan2.Init.NominalTimeSeg1 = 15U;
    hfdcan2.Init.NominalTimeSeg2 = 4U;
  }

  if (mode == 7U) {
    /* 80 MHz / (5 * 16 tq) = 1 Mbps data phase for post-save verify. */
    hfdcan2.Init.DataPrescaler = 5U;
    hfdcan2.Init.DataTimeSeg1 = 11U;
    hfdcan2.Init.DataTimeSeg2 = 4U;
  } else if (mode == 0U) {
    /* 80 MHz / (1 * 16 tq) = 5 Mbps, 75% sample point. */
    hfdcan2.Init.DataPrescaler = 1U;
    hfdcan2.Init.DataTimeSeg1 = 11U;
    hfdcan2.Init.DataTimeSeg2 = 4U;
  } else if (mode == 2U) {
    hfdcan2.Init.DataPrescaler = 4U;
    hfdcan2.Init.DataTimeSeg1 = 15U;
    hfdcan2.Init.DataTimeSeg2 = 4U;
  } else if (mode == 3U || mode == 4U) {
    hfdcan2.Init.DataPrescaler = 2U;
    hfdcan2.Init.DataTimeSeg1 = 5U;
    hfdcan2.Init.DataTimeSeg2 = 2U;
  } else if (mode == 5U || mode == 6U) {
    hfdcan2.Init.DataPrescaler = 1U;
    hfdcan2.Init.DataTimeSeg1 = 11U;
    hfdcan2.Init.DataTimeSeg2 = 4U;
  } else {
    hfdcan2.Init.DataPrescaler = 1U;
    hfdcan2.Init.DataTimeSeg1 = 13U;
    hfdcan2.Init.DataTimeSeg2 = 2U;
  }

  if (HAL_FDCAN_Init(&hfdcan2) != HAL_OK)
    return HAL_ERROR;
  if (mode != 2U &&
      (HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan2, 0U, 0U) != HAL_OK ||
       HAL_FDCAN_EnableTxDelayCompensation(&hfdcan2) != HAL_OK))
    return HAL_ERROR;
  if (start_bus(&hfdcan2) != HAL_OK)
    return HAL_ERROR;
  return HAL_OK;
}

HAL_StatusTypeDef DM_MotorGetState(uint8_t index, DM_MotorState *state)
{
  uint32_t primask;
  if (state == NULL || index == 0U || index >= DM_MOTOR_SLOT_COUNT ||
      !motors[index].registered)
    return HAL_ERROR;
  primask = __get_PRIMASK();
  __disable_irq();
  memcpy(state, (const void *)&motors[index].state, sizeof(*state));
  __set_PRIMASK(primask);
  return HAL_OK;
}

static HAL_StatusTypeDef send_special(uint8_t index, uint8_t command)
{
  uint8_t data[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU,
                     0xFFU, 0xFFU, 0xFFU, command};
  if (index == 0U || index >= DM_MOTOR_SLOT_COUNT || !motors[index].registered)
    return HAL_ERROR;
  return send_frame(index, motors[index].config.can_id, data);
}

HAL_StatusTypeDef DM_MotorSaveZero(uint8_t index)
{
  DM_MotorState state;
  if (index == 0U || index >= DM_MOTOR_SLOT_COUNT || !motors[index].registered ||
      motors[index].config.model != DM_MODEL_4310 ||
      motors[index].config.mode != DM_MODE_MIT ||
      DM_MotorGetState(index, &state) != HAL_OK || !state.valid ||
      state.error != 0U || (int32_t)(HAL_GetTick() - state.last_rx_ms) > 50)
    return HAL_ERROR;
  return send_special(index, 0xFEU);
}

/* Feedback request format matches refresh_motor_status in:
 * https://github.com/cmjang/DM_Motor_Control/blob/main/damiao.h
 */
HAL_StatusTypeDef DM_MotorRequestFeedback(uint8_t index)
{
  uint16_t can_id;
  uint8_t data[8] = {0U};
  DM_MotorState state;
  if (index == 0U || index >= DM_MOTOR_SLOT_COUNT || !motors[index].registered)
    return HAL_ERROR;
  /* Disabled CC replies are absent/intermittent on the connected firmware. While confirmed
   * disabled, a neutral MIT frame obtains feedback without holding torque.
   * Never replace an enabled motor's command with this diagnostic refresh.
   * Fresh-disable acknowledgement bootstraps the polling sequence.
   */
  if ((motors[index].config.model == DM_MODEL_H6215 || motors[index].config.model == DM_MODEL_4310) &&
      motors[index].config.mode == DM_MODE_MIT &&
      DM_MotorGetState(index, &state) == HAL_OK && state.valid &&
      state.error == 0U &&
      (int32_t)(HAL_GetTick() - state.last_rx_ms) <= 50)
    return DM_MotorSendMIT(index,0.0f,0.0f,0.0f,0.0f,0.0f);
  can_id = motors[index].config.can_id;
  data[0] = (uint8_t)can_id;
  data[1] = (uint8_t)(can_id >> 8);
  data[2] = 0xCCU;
  /* Use the documented four-byte H6215 feedback request. The connected
   * 5406 wheels have not replied to either four- or eight-byte requests;
   * do not infer valid feedback from transmit success.
   */
  return send_frame_length(index, 0x7FFU, data, DM_CAN_FRAME_CLASSIC,
      motors[index].config.model == DM_MODEL_H6215 ? FDCAN_DLC_BYTES_4 : FDCAN_DLC_BYTES_8);
}

HAL_StatusTypeDef DM_MotorReadRegister(uint8_t index, uint8_t rid)
{
  uint16_t can_id;
  uint8_t data[8] = {0U};
  if (index == 0U || index >= DM_MOTOR_SLOT_COUNT || !motors[index].registered)
    return HAL_ERROR;
  can_id = motors[index].config.can_id;
  data[0] = (uint8_t)can_id;
  data[1] = (uint8_t)(can_id >> 8);
  data[2] = 0x33U;
  data[3] = rid;
  return send_frame(index, 0x7FFU, data);
}

HAL_StatusTypeDef DM_MotorWriteControlMode(uint8_t index, DM_Mode mode)
{
  uint16_t can_id;
  uint8_t data[8] = {0U};
  if (index == 0U || index >= DM_MOTOR_SLOT_COUNT || !motors[index].registered ||
      (mode != DM_MODE_MIT && mode != DM_MODE_VELOCITY)) return HAL_ERROR;
  can_id = motors[index].config.can_id;
  data[0] = (uint8_t)can_id;
  data[1] = (uint8_t)(can_id >> 8);
  data[2] = 0x55U;
  data[3] = 0x0AU;
  data[4] = (uint8_t)mode;
  return send_frame(index, 0x7FFU, data);
}

HAL_StatusTypeDef DM_MotorSaveControlMode(uint8_t index)
{
  uint16_t can_id;
  uint8_t data[8] = {0U};
  if (index == 0U || index >= DM_MOTOR_SLOT_COUNT || !motors[index].registered)
    return HAL_ERROR;
  can_id = motors[index].config.can_id;
  data[0] = (uint8_t)can_id;
  data[1] = (uint8_t)(can_id >> 8);
  data[2] = 0xAAU;
  data[3] = 0x0AU;
  return send_frame(index, 0x7FFU, data);
}

HAL_StatusTypeDef DM_MotorReadCanBaud(uint8_t index,
                                      DM_CANFrameFormat frame_format)
{
  uint16_t can_id;
  uint8_t data[8] = {0U};

  if (index == 0U || index >= DM_MOTOR_SLOT_COUNT ||
      !motors[index].registered)
    return HAL_ERROR;

  can_id = motors[index].config.can_id;
  data[0] = (uint8_t)can_id;
  data[1] = (uint8_t)(can_id >> 8);
  data[2] = 0x33U; /* Read register. */
  data[3] = 0x23U; /* can_br. */
  dm_can_baud_read_valid = 0U;
  dm_can_baud_read_code = 0U;
  dm_can_baud_read_can_id = can_id;
  dm_can_baud_last_response_id = 0U;
  memset((void *)dm_can_baud_last_response, 0,
         sizeof(dm_can_baud_last_response));
  return send_frame_ex(index, 0x7FFU, data, frame_format);
}

HAL_StatusTypeDef DM_MotorWriteCanBaud(uint8_t index, uint32_t baud_code,
                                       DM_CANFrameFormat frame_format)
{
  uint16_t can_id;
  uint8_t data[8];

  /* DM4310 can_br register: 0=125K, 1=200K, 2=250K, 3=500K,
   * 4=1M, 5=2M, 6=2.5M, 7=3.2M, 8=4M, 9=5M. */
  if (index == 0U || index >= DM_MOTOR_SLOT_COUNT ||
      !motors[index].registered || baud_code > 9U)
    return HAL_ERROR;

  can_id = motors[index].config.can_id;

  /* DM parameter protocol uses the broadcast frame ID 0x7FF. The target
   * motor CAN ID is carried in D0/D1; parameter values are little-endian in
   * D4..D7. Write command: D2=0x55, register ID (can_br)=0x23 in D3. */
  data[0] = (uint8_t)can_id;
  data[1] = (uint8_t)(can_id >> 8);
  data[2] = 0x55U;
  data[3] = 0x23U;
  data[4] = (uint8_t)baud_code;
  data[5] = 0U;
  data[6] = 0U;
  data[7] = 0U;
  return send_frame_ex(index, 0x7FFU, data, frame_format);
}

HAL_StatusTypeDef DM_MotorSaveCanBaud(uint8_t index,
                                      DM_CANFrameFormat frame_format)
{
  uint16_t can_id;
  uint8_t data[8] = {0U};

  if (index == 0U || index >= DM_MOTOR_SLOT_COUNT ||
      !motors[index].registered)
    return HAL_ERROR;

  can_id = motors[index].config.can_id;
  data[0] = (uint8_t)can_id;
  data[1] = (uint8_t)(can_id >> 8);
  data[2] = 0xAAU;
  data[3] = 0x23U;
  return send_frame_ex(index, 0x7FFU, data, frame_format);
}

HAL_StatusTypeDef DM_MotorSetCanBaud(uint8_t index, uint32_t baud_code,
                                     DM_CANFrameFormat frame_format)
{
  HAL_StatusTypeDef status = DM_MotorWriteCanBaud(index, baud_code,
                                                   frame_format);
  if (status != HAL_OK)
    return status;

  /* Allow the write to settle before issuing the flash-save command. */
  HAL_Delay(100U);
  return DM_MotorSaveCanBaud(index, frame_format);
}

HAL_StatusTypeDef DM_MotorEnable(uint8_t index)
{
  return send_special(index, 0xFCU);
}

HAL_StatusTypeDef DM_MotorDisable(uint8_t index)
{
  return send_special(index, 0xFDU);
}

HAL_StatusTypeDef DM_MotorSendMIT(uint8_t index, float position_rad,
                                  float velocity_rad_s, float kp, float kd,
                                  float torque_nm)
{
  const DM_MotorConfig *config;
  uint32_t p, v, k_p, k_d, t;
  uint8_t data[8];

  if (index == 0U || index >= DM_MOTOR_SLOT_COUNT || !motors[index].registered ||
      motors[index].config.mode != DM_MODE_MIT)
    return HAL_ERROR;
  config = &motors[index].config;
  if (!in_range(position_rad, -config->p_max, config->p_max) ||
      !in_range(velocity_rad_s, -config->v_max, config->v_max) ||
      !in_range(kp, 0.0f, 500.0f) || !in_range(kd, 0.0f, 5.0f) ||
      !in_range(torque_nm, -config->t_max, config->t_max))
    return HAL_ERROR;

  p = float_to_uint(position_rad, -config->p_max, config->p_max, 16U);
  v = float_to_uint(velocity_rad_s, -config->v_max, config->v_max, 12U);
  k_p = float_to_uint(kp, 0.0f, 500.0f, 12U);
  k_d = float_to_uint(kd, 0.0f, 5.0f, 12U);
  t = float_to_uint(torque_nm, -config->t_max, config->t_max, 12U);
  data[0] = (uint8_t)(p >> 8);
  data[1] = (uint8_t)p;
  data[2] = (uint8_t)(v >> 4);
  data[3] = (uint8_t)((v << 4) | (k_p >> 8));
  data[4] = (uint8_t)k_p;
  data[5] = (uint8_t)(k_d >> 4);
  data[6] = (uint8_t)((k_d << 4) | (t >> 8));
  data[7] = (uint8_t)t;
  return send_frame(index, config->can_id, data);
}

HAL_StatusTypeDef DM_MotorSendVelocity(uint8_t index, float velocity_rad_s)
{
  const DM_MotorConfig *config;
  uint8_t data[8] = {0};

  /* H6215 speed requests now use MIT damping per the updated deployment README. */
  if (index > 0U && index < DM_MOTOR_SLOT_COUNT && motors[index].registered &&
      motors[index].config.model == DM_MODEL_H6215 && motors[index].config.mode == DM_MODE_MIT)
    return DM_MotorSendMIT(index,0.0f,velocity_rad_s,0.0f,0.2f,0.0f);
  if (index == 0U || index >= DM_MOTOR_SLOT_COUNT || !motors[index].registered ||
      motors[index].config.mode != DM_MODE_VELOCITY)
    return HAL_ERROR;
  config = &motors[index].config;
  if (!in_range(velocity_rad_s, -config->v_max, config->v_max))
    return HAL_ERROR;
  /* STM32H723 is little endian; Damiao velocity mode uses float32 LE. */
  memcpy(data, &velocity_rad_s, sizeof(float));
  /* H6215 manual: velocity command is exactly one float32 (DLC 4). */
  return send_frame_length(index, (uint16_t)(0x200U + config->can_id), data,
                           DM_CAN_FRAME_CLASSIC, FDCAN_DLC_BYTES_4);
}

static void receive_feedback(DM_Bus bus, const FDCAN_RxHeaderTypeDef *header,
                             const uint8_t data[8])
{
  DM_MotorEntry *motor;
  const DM_MotorConfig *config;
  uint32_t p, v, t;
  uint8_t i;

  if (header->IdType != FDCAN_STANDARD_ID ||
      header->RxFrameType != FDCAN_DATA_FRAME ||
      (header->DataLength != FDCAN_DLC_BYTES_8 &&
       header->DataLength != FDCAN_DLC_BYTES_4))
    return;

  for (i = 1U; i < DM_MOTOR_SLOT_COUNT; ++i) {
    motor = &motors[i];
    if (!motor->registered || motor->config.bus != bus ||
        motor->config.feedback_id != header->Identifier)
      continue;
    config = &motor->config;
    if (data[0] == (uint8_t)config->can_id &&
        data[1] == (uint8_t)(config->can_id >> 8) &&
        data[2] == 0xAAU && data[3] == 0x01U) {
      dm_motor_save_ack_count[i]++;
      return;
    }
    if (header->DataLength != FDCAN_DLC_BYTES_8) return;
    /* Parameter replies use the SAME MST_ID as status feedback. Never
     * decode register bytes as packed position/velocity/torque/status.
     */
    if (data[0] == (uint8_t)config->can_id &&
        data[1] == (uint8_t)(config->can_id >> 8) &&
        (data[2] == 0x33U || data[2] == 0x55U)) {
      static const uint8_t kin_rid[3] = {20U,80U,81U};
      for (uint32_t k = 0U; k < 3U; ++k) {
        if (data[3] == kin_rid[k]) {
          dm_motor_kinematics[i].value[k] = (uint32_t)data[4] |
            ((uint32_t)data[5] << 8) | ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 24);
          dm_motor_kinematics[i].last_rx_ms[k] = HAL_GetTick();
          dm_motor_kinematics[i].rx_count[k]++;
          dm_motor_kinematics[i].valid_mask |= 1UL << k;
        }
      }
      static const uint8_t prot_rid[5] = {0U, 1U, 2U, 3U, 23U};
      for (uint32_t pk = 0U; pk < 5U; ++pk) {
        if (data[3] == prot_rid[pk]) {
          dm_motor_prot_val[i][pk] = (uint32_t)data[4] |
              ((uint32_t)data[5] << 8) | ((uint32_t)data[6] << 16) |
              ((uint32_t)data[7] << 24);
          dm_motor_prot_mask[i] |= 1UL << pk;
        }
      }
      for (uint32_t slot = 0U; slot < DM_DIAGNOSTIC_REG_COUNT; ++slot) {
        if (data[3] == diagnostic_rid[slot]) {
          dm_motor_diagnostic[i].value[slot] = (uint32_t)data[4] |
              ((uint32_t)data[5] << 8) | ((uint32_t)data[6] << 16) |
              ((uint32_t)data[7] << 24);
          dm_motor_diagnostic[i].last_rx_ms[slot] = HAL_GetTick();
          dm_motor_diagnostic[i].rx_count[slot]++;
          dm_motor_diagnostic[i].valid_mask |= 1UL << slot;
          break;
        }
      }
      return;
    }
    p = ((uint32_t)data[1] << 8) | data[2];
    v = ((uint32_t)data[3] << 4) | (data[4] >> 4);
    t = ((uint32_t)(data[4] & 0x0FU) << 8) | data[5];
    motor->state.position_rad = uint_to_float(p, -config->p_max,
                                               config->p_max, 16U);
    motor->state.velocity_rad_s = uint_to_float(v, -config->v_max,
                                                 config->v_max, 12U);
    motor->state.torque_nm = uint_to_float(t, -config->t_max,
                                           config->t_max, 12U);
    motor->state.error = data[0] >> 4;
    motor->state.last_rx_ms = HAL_GetTick();
    motor->state.rx_count++;
    motor->state.valid = 1U;
    return;
  }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t flags)
{
  FDCAN_RxHeaderTypeDef header;
  uint8_t data[8];
  DM_Bus bus;

  if ((flags & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U) return;
  bus = (hfdcan == &hfdcan1) ? DM_BUS_1 : DM_BUS_2;
  while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U) {
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0,
                               &header, data) != HAL_OK)
      break;
    if (hfdcan == &hfdcan1) {
      dm_can1_rx_total++;
      dm_can1_last_rx_id = header.Identifier;
      dm_can1_last_rx_dlc = header.DataLength;
      dm_can1_last_rx_data0 = data[0];
    } else if (hfdcan == &hfdcan2) {
      dm_can2_rx_total++;
      dm_can2_last_rx_id = header.Identifier;
      dm_can2_last_rx_dlc = header.DataLength;
      dm_can2_last_rx_data0 = data[0];
    }
    if (hfdcan == &hfdcan2 &&
        (header.Identifier == (uint32_t)(dm_can_baud_read_can_id + 0x10U) ||
         header.Identifier == 0x7FFU)) {
      uint8_t response_i;
      dm_can_baud_last_response_id = header.Identifier;
      for (response_i = 0U; response_i < 8U; ++response_i)
        dm_can_baud_last_response[response_i] = data[response_i];
    }
    /* Parameter read responses echo CANID, command and register ID. */
    if (header.IdType == FDCAN_STANDARD_ID &&
        header.RxFrameType == FDCAN_DATA_FRAME &&
        header.DataLength == FDCAN_DLC_BYTES_8 &&
        hfdcan == &hfdcan2 &&
        header.Identifier == (uint32_t)(dm_can_baud_read_can_id + 0x10U) &&
        data[3] == 0x23U &&
        (data[2] == 0x33U || data[2] == 0x55U) &&
        data[0] == (uint8_t)dm_can_baud_read_can_id &&
        data[1] == (uint8_t)(dm_can_baud_read_can_id >> 8)) {
      dm_can_baud_read_code = (uint32_t)data[4] |
                              ((uint32_t)data[5] << 8) |
                              ((uint32_t)data[6] << 16) |
                              ((uint32_t)data[7] << 24);
      dm_can_baud_read_valid = 1U;
    }
    receive_feedback(bus, &header, data);
  }
}
HAL_StatusTypeDef DM_MotorAll_Init(void)
{
  DM_MotorConfig left_hip_1 = {
    .bus = DM_BUS_1,
    .model = DM_MODEL_4310,
    .mode = DM_MODE_MIT,
    .can_id = CAN_ID_LEFT_HIP_1,
    .feedback_id = 0x12,
    .p_max = 0,
    .t_max = 0,
    .v_max = 0
  };
  DM_MotorConfig left_hip_2 = {
    .bus = DM_BUS_1,
    .model = DM_MODEL_4310,
    .mode = DM_MODE_MIT,
    .can_id = CAN_ID_LEFT_HIP_2,
    .feedback_id = 0x13,
    .p_max = 0,
    .t_max = 0,
    .v_max = 0
  };
  DM_MotorConfig right_hip_1 = {
    .bus = DM_BUS_2,
    .model = DM_MODEL_4310,
    .mode = DM_MODE_MIT,
    .can_id = CAN_ID_RIGHT_HIP_1,
    .feedback_id = 0x15,
    .p_max = 0,
    .t_max = 0,
    .v_max = 0
  };
  DM_MotorConfig right_hip_2 = {
    .bus = DM_BUS_2,
    .model = DM_MODEL_4310,
    .mode = DM_MODE_MIT,
    .can_id = CAN_ID_RIGHT_HIP_2,
    .feedback_id = 0x16,
    .p_max = 0,
    .t_max = 0,
    .v_max = 0
  };
  DM_MotorConfig left_wheel = {
    .bus = DM_BUS_1,
    .model = DM_MODEL_H6215,
    .mode = DM_MODE_MIT,
    .can_id = CAN_ID_LEFT_WHEEL,
    .feedback_id = 0x11,
    .p_max = 0,
    .t_max = 0,
    .v_max = 0
  };
  DM_MotorConfig right_wheel = {
    .bus = DM_BUS_2,
    .model = DM_MODEL_H6215,
    .mode = DM_MODE_MIT,
    .can_id = CAN_ID_RIGHT_WHEEL,
    .feedback_id = 0x14,
    .p_max = 0,
    .t_max = 0,
    .v_max = 0
  };
  /* 180 deg Z-aligned frame: CAN2 (0x04/0x05/0x06) is LEFT, CAN1 (0x01/0x02/0x03) is RIGHT.
   * Front/rear hip pairs swapped (2<->3, 5<->6) to match current physical front/rear gear mounting. */
  if (DM_MotorRegister(2, &right_hip_2) != HAL_OK) return HAL_ERROR;
  if (DM_MotorRegister(3, &right_hip_1) != HAL_OK) return HAL_ERROR;
  if (DM_MotorRegister(5, &left_hip_2) != HAL_OK) return HAL_ERROR;
  if (DM_MotorRegister(6, &left_hip_1) != HAL_OK) return HAL_ERROR;
  if (DM_MotorRegister(1, &right_wheel) != HAL_OK) return HAL_ERROR;
  if (DM_MotorRegister(4, &left_wheel) != HAL_OK) return HAL_ERROR;
  return HAL_OK;

}

HAL_StatusTypeDef DM_MotorCorrectL2GearRatio(void)
{
  DM_MotorState state;
  uint8_t data[8] = {3U,0U,0x55U,20U,0U,0U,0x20U,0x41U}; /* float32 10 */
  if (motors[3U].config.can_id != 3U ||
      motors[3U].config.bus != DM_BUS_1 ||
      DM_MotorGetState(3U,&state)!=HAL_OK || !state.valid ||
      state.error!=0U || (int32_t)(HAL_GetTick()-state.last_rx_ms)>30) return HAL_ERROR;
  return send_frame(3U,0x7FFU,data);
}
