#ifndef __CRSF_H__
#define __CRSF_H__

#include "main.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ELRS / CRSF 协议常量 */
#define CRSF_SYNC_BYTE               0xC8U
#define CRSF_FRAMETYPE_LINK_STATS    0x14U
#define CRSF_FRAMETYPE_RC_CHANNELS   0x16U
#define CRSF_CHANNEL_COUNT           16U
#define CRSF_RX_BUF_SIZE             64U   /* 32 字节的整数倍，匹配 Cortex-M7 D-Cache 缓存行 */

/* CRSF 11-bit 通道标称范围 (对应 988 ~ 1500 ~ 2012 us) */
#define CRSF_CH_MIN                  172.0f
#define CRSF_CH_MID                  992.0f
#define CRSF_CH_MAX                  1811.0f

typedef struct {
  uint16_t raw[CRSF_CHANNEL_COUNT];   /* 原始 11-bit 通道值 (172 ~ 1811) */
  float    norm[CRSF_CHANNEL_COUNT];  /* 归一化通道值 [-1.0, +1.0] */
  uint8_t  link_quality;              /* 上行链路质量 LQ (0 ~ 100%) */
  int8_t   rssi_dbm;                  /* 接收信号强度 RSSI [dBm] */
  uint8_t  link_ok;                   /* 1=收到过合法 RC 帧且未超时 */
  uint32_t last_rx_ms;                /* 最近一次合法 RC 帧时间戳 [ms] */
  uint32_t rx_count;                  /* 累计合法 RC 帧计数 */
  uint32_t crc_error_count;           /* CRC 校验失败计数 */
  uint32_t uart_error_count;          /* 串口错误重启计数 */
} CRSF_State;

extern volatile CRSF_State crsf_state;

/**
  * @brief  初始化 CRSF 串口 DMA 空闲中断接收 (ReceiveToIdle_DMA)
  */
HAL_StatusTypeDef CRSF_Init(UART_HandleTypeDef *huart);

/**
  * @brief  检查遥控链路是否在线（超期返回 0）
  */
uint8_t CRSF_IsOnline(uint32_t now_ms, uint32_t timeout_ms);

/**
  * @brief  对归一化通道施加对称死区并重新线性映射到 [-1.0, +1.0]
  */
float CRSF_ApplyDeadzone(float value, float deadzone);

#ifdef __cplusplus
}
#endif

#endif /* __CRSF_H__ */
