/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "fdcan.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "dm_motor.h"
#include "spi.h"
#include "bmi088_gyro.h"
#include "bmi088_accel.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* Watch these with SWD to locate a failed motor bring-up. */
volatile uint32_t dm_init_stage;
volatile HAL_StatusTypeDef dm_enable_result = HAL_ERROR;
volatile HAL_StatusTypeDef dm_can_baud_result = HAL_ERROR;
volatile HAL_StatusTypeDef dm_can_baud_probe_result = HAL_ERROR;
volatile HAL_StatusTypeDef dm_can_baud_verify_result = HAL_ERROR;
volatile HAL_StatusTypeDef dm_can_baud_disable_result = HAL_ERROR;
volatile HAL_StatusTypeDef dm_can_baud_save_result = HAL_ERROR;
volatile uint32_t dm_can_baud_stage;
volatile uint32_t dm_can_baud_probe_mode;
volatile uint32_t dm_can_baud_probe_format;
volatile uint32_t dm_can_baud_id6_valid;
volatile uint32_t dm_can_baud_id6_code;
volatile uint32_t dm_can_baud_id6_rx_total;
volatile uint32_t dm_can_baud_id6_response_id;
volatile uint32_t dm_can_baud_id5_valid;
volatile uint32_t dm_can_baud_id5_code;
volatile uint32_t dm_can_baud_id5_rx_total;
volatile uint32_t dm_can_baud_id5_response_id;
volatile HAL_StatusTypeDef dm_can_baud_id5_fd75_result = HAL_ERROR;
volatile uint32_t dm_can_baud_id5_fd75_valid;
volatile uint32_t dm_can_baud_id5_fd75_code;
volatile uint32_t dm_can_baud_id5_fd75_rx_total;
volatile uint32_t dm_can_baud_id5_fd75_response_id;
volatile HAL_StatusTypeDef dm_can_baud_id5_fd875_result = HAL_ERROR;
volatile uint32_t dm_can_baud_id5_fd875_valid;
volatile uint32_t dm_can_baud_id5_fd875_code;
volatile uint32_t dm_can_baud_id5_fd875_rx_total;
volatile uint32_t dm_can_baud_id5_fd875_response_id;
volatile uint32_t dm_can2_diag_cccr;
volatile uint32_t dm_can2_diag_nbtp;
volatile uint32_t dm_can2_diag_dbtp;
volatile uint32_t dm_can2_diag_ecr;
volatile uint32_t dm_can2_diag_psr;
volatile uint32_t dm_can2_diag_txfqs;
volatile uint32_t dm_can2_diag_apb1henr;
volatile uint32_t dm_can2_diag_d2ccip1r;
volatile uint32_t dm_can2_diag_gpiob_moder;
volatile uint32_t dm_can2_diag_gpiob_afrl;
volatile HAL_StatusTypeDef dm_enable_status[7];
volatile uint32_t dm_enable_attempts;
volatile uint32_t dm_can1_bus_off;
volatile uint32_t dm_can1_tx_errors;
volatile uint32_t dm_motor3_rx_count;
volatile uint32_t dm_motor3_error;
volatile uint32_t dm_motor6_rx_count;
volatile uint32_t dm_motor6_error;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void Board_Motor_Power_Enable(void)
{
  GPIO_InitTypeDef power_gpio = {0};
  __HAL_RCC_GPIOC_CLK_ENABLE();
  /* PC13/PC14: 24V 可控电源输出; PC15: 5V 外设/舵机排针可控电源输出 */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15, GPIO_PIN_RESET);
  power_gpio.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
  power_gpio.Mode = GPIO_MODE_OUTPUT_PP;
  power_gpio.Pull = GPIO_NOPULL;
  power_gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &power_gpio);
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15, GPIO_PIN_SET);
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* Enable the CPU Cache */

  /* Enable I-Cache---------------------------------------------------------*/
  SCB_EnableICache();

  /* Enable D-Cache---------------------------------------------------------*/
  SCB_EnableDCache();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_FDCAN1_Init();
  MX_FDCAN2_Init();
  MX_USART1_UART_Init();
  MX_SPI2_Init();
  /* USER CODE BEGIN 2 */
  bmi088_gyro_init_status = BMI088_Gyro_Init();
  bmi088_accel_init_status = BMI088_Accel_Init();
  /* Register motors here after confirming their ESC_ID, MST_ID and mode.
   * Example (IDs are illustrative only):
   * DM_MotorConfig hip = {DM_BUS_1, DM_MODEL_4310, DM_MODE_MIT,
   *                       1, 0x11, 0.0f, 0.0f, 0.0f};
   * if (DM_MotorRegister(0, &hip) != HAL_OK) Error_Handler();
   * No motor is enabled automatically.
   */
 
  if (DM_MotorAll_Init() != HAL_OK) Error_Handler();
  if (DM_CAN_Init() != HAL_OK) Error_Handler();
  /* XT30 motor supplies: CAN1 uses PC14, CAN2 uses PC13. */
  Board_Motor_Power_Enable();
  HAL_Delay(1500U);
  //电机使能
  /* Boot is passive. Motion requires an explicit controller request. */
  for (uint8_t motor_id = 1U; motor_id <= DM_MOTOR_COUNT; ++motor_id) {
    (void)DM_MotorDisable(motor_id);
    HAL_Delay(10U);
    (void)DM_MotorDisable(motor_id);
    HAL_Delay(10U);
  }
  /* One-shot read-only protection register query while all motors are disabled. */
  {
    static const uint8_t prot_rids[5] = {0U, 1U, 2U, 3U, 23U};
    for (uint8_t motor_id = 1U; motor_id <= DM_MOTOR_COUNT; ++motor_id) {
      for (uint8_t ri = 0U; ri < 5U; ++ri) {
        (void)DM_MotorReadRegister(motor_id, prot_rids[ri]);
        HAL_Delay(3U);
      }
    }
    HAL_Delay(20U);
  }
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();  /* Call init function for freertos objects (in cmsis_os2.c) */
  MX_FREERTOS_Init();

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 6;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
