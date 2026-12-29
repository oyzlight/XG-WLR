#ifndef SPI_H
#define SPI_H

#include "main.h"

/* DM-MC02 official CtrBoard-H7_IMU wiring. Both chip selects are active low. */
#define BMI088_ACC_CS_GPIO_Port GPIOC
#define BMI088_ACC_CS_Pin GPIO_PIN_0
#define BMI088_GYRO_CS_GPIO_Port GPIOC
#define BMI088_GYRO_CS_Pin GPIO_PIN_3

extern SPI_HandleTypeDef hspi2;
void MX_SPI2_Init(void);

#endif /* SPI_H */
