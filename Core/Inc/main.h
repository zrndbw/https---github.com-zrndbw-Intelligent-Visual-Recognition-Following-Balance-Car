/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
extern ADC_HandleTypeDef hadc1;
extern DMA_HandleTypeDef hdma_adc1;
 
extern I2C_HandleTypeDef hi2c1;
 
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim5;
 
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart2_rx;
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
#define YAW_STEP_Pin GPIO_PIN_2
#define YAW_STEP_GPIO_Port GPIOE
#define YAW_DIR_Pin GPIO_PIN_3
#define YAW_DIR_GPIO_Port GPIOE
#define PITCH_STEP_Pin GPIO_PIN_4
#define PITCH_STEP_GPIO_Port GPIOE
#define PITCH_DIR_Pin GPIO_PIN_5
#define PITCH_DIR_GPIO_Port GPIOE
#define LED_STATUS_Pin GPIO_PIN_13
#define LED_STATUS_GPIO_Port GPIOC
#define LED_AIM_Pin GPIO_PIN_14
#define LED_AIM_GPIO_Port GPIOC
#define OLED_SDA_Pin GPIO_PIN_0
#define OLED_SDA_GPIO_Port GPIOF
#define OLED_SCL_Pin GPIO_PIN_1
#define OLED_SCL_GPIO_Port GPIOF
#define LEFT_MOTOR_AIN1_Pin GPIO_PIN_12
#define LEFT_MOTOR_AIN1_GPIO_Port GPIOD
#define LEFT_MOTOR_AIN2_Pin GPIO_PIN_13
#define LEFT_MOTOR_AIN2_GPIO_Port GPIOD
#define RIGHT_MOTOR_BIN1_Pin GPIO_PIN_14
#define RIGHT_MOTOR_BIN1_GPIO_Port GPIOD
#define RIGHT_MOTOR_BIN2_Pin GPIO_PIN_15
#define RIGHT_MOTOR_BIN2_GPIO_Port GPIOD
#define CHE_SCAN_Pin GPIO_PIN_6
#define CHE_SCAN_GPIO_Port GPIOG
#define CHE_CONTROL_Pin GPIO_PIN_7
#define CHE_CONTROL_GPIO_Port GPIOG
#define LASER_TTL_Pin GPIO_PIN_0
#define LASER_TTL_GPIO_Port GPIOD

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
