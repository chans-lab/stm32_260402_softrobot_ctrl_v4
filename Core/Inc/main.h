/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include <stdint.h>
#include <stdbool.h>
#include "can_fifo.h"

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
#define WATCH_DOG_ON	0

//--------------------------------------------------------------------------------------------
// GCC/Clang: 내장 바이트 스왑
static inline uint16_t bswap16(uint16_t x){ return __builtin_bswap16(x); }
static inline uint32_t bswap32(uint32_t x){ return __builtin_bswap32(x); }
static inline uint64_t bswap64(uint64_t x){ return __builtin_bswap64(x); }

// 바이트 배열 -> 정수 (빅 엔디안 소스)
static inline uint16_t be16(const uint8_t *p){ return (uint16_t)p[0]<<8 | p[1]; }
static inline uint32_t be32(const uint8_t *p){ return (uint32_t)p[0]<<24 | (uint32_t)p[1]<<16 | (uint32_t)p[2]<<8 | p[3]; }

// 바이트 배열 -> 정수 (리틀 엔디안 소스)
static inline uint16_t le16(const uint8_t *p){ return (uint16_t)p[1]<<8 | p[0]; }
static inline uint32_t le32(const uint8_t *p){ return (uint32_t)p[3]<<24 | (uint32_t)p[2]<<16 | (uint32_t)p[1]<<8 | p[0]; }

// 정수 -> 바이트 배열 (빅 엔디안 타겟)
static inline void put_be16(uint8_t *p, uint16_t v){ p[0]=v>>8; p[1]=v; }
static inline void put_be32(uint8_t *p, uint32_t v){ p[0]=v>>24; p[1]=v>>16; p[2]=v>>8; p[3]=v; }

// 정수 -> 바이트 배열 (리틀 엔디안 타겟)
static inline void put_le16(uint8_t *p, uint16_t v){ p[0]=v; p[1]=v>>8; }
static inline void put_le32(uint8_t *p, uint32_t v){ p[0]=v; p[1]=v>>8; p[2]=v>>16; p[3]=v>>24; }

//--------------------------------------------------------------------------------------------
typedef struct __attribute__((packed)) {
	uint8_t header[4];
//	IMU_Data_t imu[2];
	skku_data_typedef skku;
	uint8_t crc;
} ESP_SPI_Data_t;

typedef union {
	ESP_SPI_Data_t struc;
	uint8_t u8[sizeof(ESP_SPI_Data_t)];
} ESP_SPI_Data_union_t;

//--------------------------------------------------------------------------------------------
typedef enum {
    SYSTEM_INIT				= 0,
    SYSTEM_IDLE				= 1,
    SYSTEM_GO				= 2,
    SYSTEM_BUSY				= 3,
    SYSTEM_STOP				= 4,
    SYSTEM_PARAM_SETUP		= 5,
    SYSTEM_ERROR			= 99
} System_State_t;

typedef struct {
    uint8_t 		flag_fifo_sync;
	uint32_t 		count_fifo_sync;
	uint32_t 		count_fifo;
	System_State_t 	state;
	uint8_t			flag_display;
} System_Manager_t;

typedef struct {
	uint16_t 	th_adc12[4];
	float		th_imu1_rpy[3];
	float		th_imu2_rpy[3];
//	uint16_t	set_temp;
	float		set_temp;
//    uint16_t 	state_temp;
	float 	state_temp;
	uint16_t	mon_temp[CTRL_CH];
	uint8_t		mon_pwm[CTRL_CH];
	uint8_t		mon_fan[CTRL_CH];
//	uint8_t 	state_fan;
//	float		state_temp;
} Exp_Manager_t;

//typedef union {
//	Exp_Manager_t	struc;
//	uint8_t			u8[8];
//} Exp_Manager_union_t;

typedef struct {
	uint8_t		flag_esp_tx;
	uint8_t		flag_wifi_conn;
	uint8_t		flag_spi_rx_ready;
	uint8_t		flag_stm_tx_ready;
	ESP_SPI_Data_union_t spi_tx;
	ESP_SPI_Data_union_t spi_rx;
	uint16_t	spi_len;
} ESP_Manager_t;

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */
#define GPIO_WRITE_0(PORTx, PINx)	(PORTx->BSRR = (uint32_t)PINx << 16U)
#define GPIO_WRITE_1(PORTx, PINx)	(PORTx->BSRR = PINx)
//#define GPIO_TOGGLE(PORTx, PINx)	(PORTx->BSRR = (((PORTx->ODR) & PINx) << 16U) | (~(PORTx->ODR) & PINx))
#define GPIO_TOGGLE(PORTx, PINx) 	((PORTx->ODR & PINx) ? GPIO_WRITE_0(PORTx, PINx) : GPIO_WRITE_1(PORTx, PINx))
#define GPIO_READ(GPIOx, GPIO_Pin)	(((GPIOx->IDR & GPIO_Pin) != 0x00U) ? 1U : 0U)

#define ESP_CS_Enable()				GPIO_WRITE_0(ESP_CS_GPIO_Port, ESP_CS_Pin)
#define ESP_CS_Disable()			GPIO_WRITE_1(ESP_CS_GPIO_Port, ESP_CS_Pin)

#define SET_1BIT(value, pos) 		(value |= (1U<< pos))
#define CLR_1BIT(value, pos) 		(value &= (~(1U<< pos)))
#define IS_BIT_SET(value, pos) 		(value & (1U<< pos))

#define LED1_on								GPIO_WRITE_0(LED1_GPIO_Port, LED1_Pin)
#define LED1_off							GPIO_WRITE_1(LED1_GPIO_Port, LED1_Pin)
#define LED1_toggle							GPIO_TOGGLE(LED1_GPIO_Port, LED1_Pin)
#define LED2_on								GPIO_WRITE_0(LED2_GPIO_Port, LED2_Pin)
#define LED2_off							GPIO_WRITE_1(LED2_GPIO_Port, LED2_Pin)
#define LED2_toggle							GPIO_TOGGLE(LED2_GPIO_Port, LED2_Pin)

/* USER CODE END EM */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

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
