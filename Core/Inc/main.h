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
#include "stm32h7xx_hal.h"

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

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define SW_Pin GPIO_PIN_14
#define SW_GPIO_Port GPIOC
#define ALERT_Pin GPIO_PIN_15
#define ALERT_GPIO_Port GPIOC
#define BZ_Pin GPIO_PIN_1
#define BZ_GPIO_Port GPIOA
#define ESP_TX_Pin GPIO_PIN_2
#define ESP_TX_GPIO_Port GPIOA
#define ESP_RX_Pin GPIO_PIN_3
#define ESP_RX_GPIO_Port GPIOA
#define ESP_SCK_Pin GPIO_PIN_5
#define ESP_SCK_GPIO_Port GPIOA
#define ESP_MISO_Pin GPIO_PIN_6
#define ESP_MISO_GPIO_Port GPIOA
#define ESP_MOSI_Pin GPIO_PIN_7
#define ESP_MOSI_GPIO_Port GPIOA
#define ESP_CS_Pin GPIO_PIN_4
#define ESP_CS_GPIO_Port GPIOC
#define ESP_GPIO0_Pin GPIO_PIN_2
#define ESP_GPIO0_GPIO_Port GPIOB
#define ESP_GPIO1_Pin GPIO_PIN_10
#define ESP_GPIO1_GPIO_Port GPIOB
#define CAN2_RX_Pin GPIO_PIN_12
#define CAN2_RX_GPIO_Port GPIOB
#define CAN2_TX_Pin GPIO_PIN_13
#define CAN2_TX_GPIO_Port GPIOB
#define CAN2_STB_Pin GPIO_PIN_14
#define CAN2_STB_GPIO_Port GPIOB
#define CAN2_DIR_Pin GPIO_PIN_15
#define CAN2_DIR_GPIO_Port GPIOB
#define CAN2_RESET_Pin GPIO_PIN_6
#define CAN2_RESET_GPIO_Port GPIOC
#define CAN2_SYNC_Pin GPIO_PIN_7
#define CAN2_SYNC_GPIO_Port GPIOC
#define CAN1_DIR_Pin GPIO_PIN_9
#define CAN1_DIR_GPIO_Port GPIOC
#define CAN1_RESET_Pin GPIO_PIN_8
#define CAN1_RESET_GPIO_Port GPIOA
#define CAN1_SYNC_Pin GPIO_PIN_9
#define CAN1_SYNC_GPIO_Port GPIOA
#define CAN1_STB_Pin GPIO_PIN_10
#define CAN1_STB_GPIO_Port GPIOA
#define CAN1_RX_Pin GPIO_PIN_11
#define CAN1_RX_GPIO_Port GPIOA
#define CAN1_TX_Pin GPIO_PIN_12
#define CAN1_TX_GPIO_Port GPIOA
#define LED1_Pin GPIO_PIN_12
#define LED1_GPIO_Port GPIOC
#define LED2_Pin GPIO_PIN_2
#define LED2_GPIO_Port GPIOD

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
