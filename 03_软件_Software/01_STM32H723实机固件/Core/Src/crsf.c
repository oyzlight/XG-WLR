#include "crsf.h"
#include <string.h>

/*
 * STM32H723 DMA1 无法访问 DTCM (0x20000000)，必须将 DMA 接收缓冲区放在
 * D2 SRAM1 (0x30000000) 或 AXI SRAM，且按 32 字节对齐以匹配 Cortex-M7 D-Cache 行。
 */
__align(32) static uint8_t crsf_rx_dma_buf[CRSF_RX_BUF_SIZE]
    __attribute__((section(".ARM.__at_0x30000000"), zero_init));

static UART_HandleTypeDef *crsf_uart = NULL;
volatile CRSF_State crsf_state;

static uint8_t CRSF_CRC8(const uint8_t *data, uint8_t len)
{
  uint8_t crc = 0U;
  uint8_t i, b;
  for (i = 0U; i < len; ++i) {
    crc ^= data[i];
    for (b = 0U; b < 8U; ++b) {
      crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0xD5U) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

static float CRSF_Clamp(float v, float lo, float hi)
{
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static HAL_StatusTypeDef CRSF_StartReceiveDMA(void)
{
  HAL_StatusTypeDef status;
  if (crsf_uart == NULL) {
    return HAL_ERROR;
  }
  status = HAL_UARTEx_ReceiveToIdle_DMA(crsf_uart, crsf_rx_dma_buf, CRSF_RX_BUF_SIZE);
  if (status == HAL_OK && crsf_uart->hdmarx != NULL) {
    /* 关闭半传输中断，仅在串口 IDLE 空闲或满缓冲时触发回调 */
    __HAL_DMA_DISABLE_IT(crsf_uart->hdmarx, DMA_IT_HT);
  }
  return status;
}

static void CRSF_ParsePayload(uint8_t type, const uint8_t *payload, uint8_t payload_len)
{
  if (type == CRSF_FRAMETYPE_RC_CHANNELS && payload_len >= 22U) {
    uint32_t bitbuf = 0U;
    uint8_t bits = 0U;
    uint8_t ch, idx = 0U;
    for (ch = 0U; ch < CRSF_CHANNEL_COUNT; ++ch) {
      uint16_t val;
      float norm;
      while (bits < 11U) {
        bitbuf |= ((uint32_t)payload[idx++]) << bits;
        bits += 8U;
      }
      val = (uint16_t)(bitbuf & 0x7FFU);
      bitbuf >>= 11U;
      bits -= 11U;
      norm = CRSF_Clamp(((float)val - CRSF_CH_MID) / (CRSF_CH_MAX - CRSF_CH_MID), -1.0f, 1.0f);
      crsf_state.raw[ch] = val;
      crsf_state.norm[ch] = norm;
    }
    crsf_state.last_rx_ms = HAL_GetTick();
    crsf_state.rx_count++;
    crsf_state.link_ok = 1U;
  } else if (type == CRSF_FRAMETYPE_LINK_STATS && payload_len >= 10U) {
    crsf_state.rssi_dbm = -(int8_t)payload[0];
    crsf_state.link_quality = payload[2];
  }
}

static void CRSF_ProcessBuffer(const uint8_t *buf, uint16_t len)
{
  uint16_t pos = 0U;
  while (pos + 4U <= len) {
    uint8_t frame_len;
    uint16_t total_len;
    if (buf[pos] != CRSF_SYNC_BYTE) {
      pos++;
      continue;
    }
    frame_len = buf[pos + 1U];
    if (frame_len < 2U || frame_len > 62U) {
      pos++;
      continue;
    }
    total_len = (uint16_t)frame_len + 2U;
    if (pos + total_len > len) {
      break;
    }
    if (CRSF_CRC8(&buf[pos + 2U], (uint8_t)(frame_len - 1U)) == buf[pos + total_len - 1U]) {
      CRSF_ParsePayload(buf[pos + 2U], &buf[pos + 3U], (uint8_t)(frame_len - 2U));
      pos += total_len;
    } else {
      crsf_state.crc_error_count++;
      pos++;
    }
  }
}

HAL_StatusTypeDef CRSF_Init(UART_HandleTypeDef *huart)
{
  memset((void *)&crsf_state, 0, sizeof(crsf_state));
  memset(crsf_rx_dma_buf, 0, sizeof(crsf_rx_dma_buf));
  SCB_CleanInvalidateDCache_by_Addr((uint32_t *)crsf_rx_dma_buf, CRSF_RX_BUF_SIZE);
  crsf_uart = huart;
  return CRSF_StartReceiveDMA();
}

uint8_t CRSF_IsOnline(uint32_t now_ms, uint32_t timeout_ms)
{
  if (crsf_state.rx_count == 0U) {
    return 0U;
  }
  if ((now_ms - crsf_state.last_rx_ms) > timeout_ms) {
    crsf_state.link_ok = 0U;
    return 0U;
  }
  return crsf_state.link_ok;
}

float CRSF_ApplyDeadzone(float value, float deadzone)
{
  if (deadzone <= 0.0f || deadzone >= 0.99f) {
    return CRSF_Clamp(value, -1.0f, 1.0f);
  }
  if (value > deadzone) {
    return CRSF_Clamp((value - deadzone) / (1.0f - deadzone), 0.0f, 1.0f);
  }
  if (value < -deadzone) {
    return CRSF_Clamp((value + deadzone) / (1.0f - deadzone), -1.0f, 0.0f);
  }
  return 0.0f;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if (huart == crsf_uart) {
    /* 使 D-Cache 失效，确保 CPU 读取到 DMA1 写入 D2 SRAM1 的最新字节 */
    SCB_InvalidateDCache_by_Addr((uint32_t *)crsf_rx_dma_buf, CRSF_RX_BUF_SIZE);
    if (Size > 0U && Size <= CRSF_RX_BUF_SIZE) {
      CRSF_ProcessBuffer(crsf_rx_dma_buf, Size);
    }
    (void)CRSF_StartReceiveDMA();
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart == crsf_uart) {
    crsf_state.uart_error_count++;
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);
    (void)CRSF_StartReceiveDMA();
  }
}
