/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2019 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32l4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define DEBUG_BIT0_Pin GPIO_PIN_1
#define DEBUG_BIT0_GPIO_Port GPIOA
#define DEBUG_BIT1_Pin GPIO_PIN_3
#define DEBUG_BIT1_GPIO_Port GPIOA
#define IMU_INT_Pin GPIO_PIN_4
#define IMU_INT_GPIO_Port GPIOA
#define SPI_CLK_Pin GPIO_PIN_5
#define SPI_CLK_GPIO_Port GPIOA
#define I2C_SCL_Pin GPIO_PIN_7
#define I2C_SCL_GPIO_Port GPIOA
#define MOTOR_CTRL_DIR_RIGHT_Pin GPIO_PIN_0
#define MOTOR_CTRL_DIR_RIGHT_GPIO_Port GPIOB
#define LEFT_CNT_CS_N_Pin GPIO_PIN_1
#define LEFT_CNT_CS_N_GPIO_Port GPIOB
#define RIGHT_CNT_CS_N_Pin GPIO_PIN_8
#define RIGHT_CNT_CS_N_GPIO_Port GPIOA
#define MOTOR_CTRL_PWM_LEFT_Pin GPIO_PIN_9
#define MOTOR_CTRL_PWM_LEFT_GPIO_Port GPIOA
#define MOTOR_CTRL_PWM_RIGHT_Pin GPIO_PIN_10
#define MOTOR_CTRL_PWM_RIGHT_GPIO_Port GPIOA
#define SPI_MISO_Pin GPIO_PIN_11
#define SPI_MISO_GPIO_Port GPIOA
#define SPI_MOSI_Pin GPIO_PIN_12
#define SPI_MOSI_GPIO_Port GPIOA
#define I2C_SDA_Pin GPIO_PIN_4
#define I2C_SDA_GPIO_Port GPIOB
#define RIGHT_CNT_INT_N_Pin GPIO_PIN_5
#define RIGHT_CNT_INT_N_GPIO_Port GPIOB
#define RIGHT_CNT_INT_N_EXTI_IRQn EXTI9_5_IRQn
#define LEFT_CNT_INT_N_Pin GPIO_PIN_6
#define LEFT_CNT_INT_N_GPIO_Port GPIOB
#define LEFT_CNT_INT_N_EXTI_IRQn EXTI9_5_IRQn
#define MOTOR_CTRL_DIR_LEFT_Pin GPIO_PIN_7
#define MOTOR_CTRL_DIR_LEFT_GPIO_Port GPIOB
/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
