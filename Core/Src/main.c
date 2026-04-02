/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stddef.h>

#include "debug.h"
#include "fdcan.h"
#include "can_fifo.h"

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
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

FDCAN_HandleTypeDef hfdcan1;
FDCAN_HandleTypeDef hfdcan2;

I2C_HandleTypeDef hi2c4;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;
TIM_HandleTypeDef htim8;
TIM_HandleTypeDef htim15;

UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart3_tx;

/* USER CODE BEGIN PV */
System_Manager_t system;
Exp_Manager_t exp_param;
ESP_Manager_t esp;

uint32_t sys_freq = SYS_FREQ;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_FDCAN1_Init(void);
static void MX_FDCAN2_Init(void);
static void MX_I2C4_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM15_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_TIM5_Init(void);
static void MX_TIM8_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
void ESP_SPI_Tx (void);

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs);
void HAL_GPIO_EXTI_Falling_Callback(uint16_t GPIO_Pin);

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);
void System_Busy_Timer_Callback(void);
void System_Idle_Timer_Callback(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
uint8_t xor_crc(const uint8_t *data, size_t len)
{
    uint8_t crc = 0x00;

    if (data == NULL || len == 0)
        return crc;  // or 에러 처리

    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
    }

    return crc;   // 1바이트 결과
}

// N바이트 XOR 체크섬 (초기값 0x00)
void ESP_Flags_Init(void)
{
    esp.flag_spi_rx_ready = HAL_GPIO_ReadPin(ESP_IO48_GPIO_Port, ESP_IO48_Pin);
    esp.flag_wifi_conn   = HAL_GPIO_ReadPin(ESP_IO47_GPIO_Port, ESP_IO47_Pin);
    esp.flag_esp_tx      = HAL_GPIO_ReadPin(ESP_IO21_GPIO_Port, ESP_IO21_Pin);

	esp.spi_len = sizeof(ESP_SPI_Data_t);
	printf("length(ESP_SPI_Data_t) = %d\r\n", esp.spi_len);
}

void ESP_SPI_Tx (void)
{
//	esp.spi_tx2.struc.crc = xor_crc(esp.spi_tx2.u8, 52);

	esp.flag_spi_rx_ready = HAL_GPIO_ReadPin(ESP_IO48_GPIO_Port, ESP_IO48_Pin);
//	int uart_ok = LogFifo_Pushf("wifi_conn = %u, spi_rx_ready = %u\r\n", esp.flag_wifi_conn, esp.flag_spi_rx_ready);

	if (esp.flag_wifi_conn == 0 && esp.flag_spi_rx_ready == 1)
	{
		ESP_CS_Enable();
//		if (HAL_SPI_TransmitReceive_DMA(&hspi4, esp.spi_tx2.u8, esp.spi_rx2.u8, 53) != HAL_OK)
		if (HAL_SPI_TransmitReceive(&hspi4, esp.spi_tx.u8, esp.spi_rx.u8, sizeof(ESP_SPI_Data_t), 10) != HAL_OK)
		{
			Error_Handler();
		}
		ESP_CS_Disable();
	}

	int uart_ok = 0;
//	uart_ok = LogFifo_PushBin(esp.spi_tx2.u8, 51);
//	uart_ok = LogFifo_Pushf("%d %d %d %.2f %.2f %.2f\r\n", 
//		esp.spi_tx2.struc.imu[0].acc[0], esp.spi_tx2.struc.imu[0].acc[1], esp.spi_tx2.struc.imu[0].acc[2],
//		esp.spi_tx2.struc.imu[0].rpy[0], esp.spi_tx2.struc.imu[0].rpy[1], esp.spi_tx2.struc.imu[0].rpy[2]);

	if (uart_ok != 0)
		LogFifo_Push("esp uart tx fail\r\n");
	
//	static uint16_t cnt = 0;
//	printf ("%u\r\n", cnt++);
//	if (cnt == 1000)
//		cnt = 0;
}

//---------------------------------------------------------------------------------------------------------------------------------------------
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  if((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
  {
    /* Retrieve Rx messages from RX FIFO0 */
		FDCAN_RxHeaderTypeDef rx_header;
//		uint8_t rx_data[24];
		uint8_t rx_data[64];

		if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)
		{
		    Error_Handler();
		}

		if (hfdcan == &hfdcan1)
		{
//			if (rx_header.Identifier == CAN_RXID_ADC)
//			{
//			    ADC12_Data_t data_adc12;
//				memcpy(&data_adc12, rx_data, CAN1_ADC_SAMPLE_SIZE);
//			    FIFO_Push(&fifo.can1_adc12, &data_adc12);
////				printf("adc received\r\n");
//			}
//			else if (rx_header.Identifier == CAN_RXID_CTRL)
//			{
//				Buf_FDCAN_Rx_typedef data_ctrl_monitor;
//				memcpy(&data_ctrl_monitor, rx_data, 24);
//				for (uint8_t i=0; i<CTRL_CH; i++)
//				{
//					exp_param.mon_temp[i] = data_ctrl_monitor.temp[i];
//					exp_param.mon_pwm[i] = data_ctrl_monitor.pwm[i];
//					exp_param.mon_fan[i] = data_ctrl_monitor.fan[i];
//				}
////				printf("temp %u %u, pwm %u %u, fan %u %u\r\n",
////					exp_param.mon_temp[0], exp_param.mon_temp[1], exp_param.mon_pwm[0], exp_param.mon_pwm[1], exp_param.mon_fan[0], exp_param.mon_fan[1]);
//			}

			static skku_data_typedef data_skku;
			if ((rx_header.Identifier == CAN1_RXID_SKKU_START) && (rx_header.DataLength == FDCAN_DLC_BYTES_2))
			{
				data_skku.length[0] = le16(&rx_data[0]);
			}
			else if ((rx_header.Identifier == CAN1_RXID_SKKU_START+1) && (rx_header.DataLength == FDCAN_DLC_BYTES_2))
			{
				data_skku.length[1] = le16(&rx_data[0]);
			}
			else if ((rx_header.Identifier == CAN1_RXID_SKKU_START+2) && (rx_header.DataLength == FDCAN_DLC_BYTES_2))
			{
				data_skku.length[2] = le16(&rx_data[0]);
			}
			else if ((rx_header.Identifier == CAN1_RXID_SKKU_START+3) && (rx_header.DataLength == FDCAN_DLC_BYTES_2))
			{
				data_skku.length[3] = le16(&rx_data[0]);
			}
			else if ((rx_header.Identifier == CAN1_RXID_SKKU_START+4) && (rx_header.DataLength == FDCAN_DLC_BYTES_2))
			{
				data_skku.length[4] = le16(&rx_data[0]);
				
				FIFO_Push(&fifo.can1_skku, &data_skku);
//				printf("skku received\r\n");

//				memcpy(&esp.spi_tx.struc.skku, &data_skku, CAN1_SKKU_SAMPLE_SIZE);
//				esp.flag_stm_tx = 1;
			}			
		}
		else if (hfdcan == &hfdcan2)
		{
//			static IMU_Data_t data_imu;
//			memcpy(&data_imu, rx_data, CAN2_IMU_SAMPLE_SIZE);
//			if (rx_header.Identifier == CAN2_RXID_IMU_START)
//			{
//				FIFO_Push(&fifo.can1_imu[0], &data_imu);
////				LogFifo_Push("can2 imu0\r\n");
//				
////				memcpy(&esp.spi_tx.struc[0], &data_imu, CAN2_IMU_SAMPLE_SIZE);
//				memcpy(&esp.spi_tx2.struc.imu[0], &data_imu, CAN2_IMU_SAMPLE_SIZE);
//			}
//			else if (rx_header.Identifier == CAN2_RXID_IMU_START+1)
//			{
//				FIFO_Push(&fifo.can1_imu[1], &data_imu);
////				LogFifo_Push("can2 imu1\r\n");
//				
////				memcpy(&esp.spi_tx.struc[1], &data_imu, CAN2_IMU_SAMPLE_SIZE);
//				memcpy(&esp.spi_tx2.struc.imu[1], &data_imu, CAN2_IMU_SAMPLE_SIZE);
//				esp.flag_stm_tx = 1;
//			}
//			else if (rx_header.Identifier == CAN2_RXID_IMU_START+2)
//			{
//				FIFO_Push(&fifo.can1_imu[2], &data_imu);				
////				printf("imu3 received\r\n");
//			}
//			else if (rx_header.Identifier == CAN2_RXID_IMU_START+3)
//			{
//				FIFO_Push(&fifo.can1_imu[3], &data_imu);				
//			}
//			else if (rx_header.Identifier == CAN2_RXID_IMU_START+4)
//			{
//				FIFO_Push(&fifo.can1_imu[4], &data_imu);				
//			}
//			else if (rx_header.Identifier == CAN2_RXID_IMU_START+5)
//			{
//				FIFO_Push(&fifo.can1_imu[5], &data_imu);				
//			}
//			else if (rx_header.Identifier == CAN2_RXID_IMU_START+6)
//			{
//				FIFO_Push(&fifo.can1_imu[6], &data_imu);				
//			}
//			else if (rx_header.Identifier == CAN2_RXID_IMU_START+7)
//			{
//				FIFO_Push(&fifo.can1_imu[7], &data_imu);				
//			}
		
//			static ajou_flex_data_typedef data_ajou_flex;
//			if ((rx_header.Identifier == CAN2_RXID_AJOU_FLEX_START) && (rx_header.DataLength == FDCAN_DLC_BYTES_8))
//			{
//				data_ajou_flex.left[0] = be16(&rx_data[0]);
//				data_ajou_flex.left[1] = be16(&rx_data[2]);
//				data_ajou_flex.left[2] = be16(&rx_data[4]);
//				data_ajou_flex.left[3] = be16(&rx_data[6]);
//			}
//			else if ((rx_header.Identifier == CAN2_RXID_AJOU_FLEX_START+1) && (rx_header.DataLength == FDCAN_DLC_BYTES_8))
//			{
//				data_ajou_flex.right[0] = be16(&rx_data[0]);
//				data_ajou_flex.right[1] = be16(&rx_data[2]);
//				data_ajou_flex.right[2] = be16(&rx_data[4]);
//				data_ajou_flex.right[3] = be16(&rx_data[6]);
//			}
//			else if ((rx_header.Identifier == CAN2_RXID_AJOU_FLEX_START+2) && (rx_header.DataLength == FDCAN_DLC_BYTES_8))
//			{
//				data_ajou_flex.torque[0] = be16(&rx_data[0]);
//				data_ajou_flex.torque[1] = be16(&rx_data[2]);
//				data_ajou_flex.torque[2] = be16(&rx_data[4]);
//				data_ajou_flex.torque[3] = be16(&rx_data[6]);
//				
//		        FIFO_Push(&fifo.can2_ajou_flex, &data_ajou_flex);
////				printf("ajou_flex received\r\n");
//			}

//			if (rx_header.Identifier == CAN_RXID_ADC)
//			{
//				ADC12_Data_t data_adc12;
//				memcpy(&data_adc12, rx_data, CAN1_ADC_SAMPLE_SIZE);
//				FIFO_Push(&fifo.can2_adc12, &data_adc12);
////				printf("adc received\r\n");
//			}
		}		
    /* Display*/	
  }
}

void HAL_GPIO_EXTI_Falling_Callback(uint16_t GPIO_Pin) 
{
	if (GPIO_Pin == SW1_Pin)	//SPI_TX
	{
		
	}
	else if (GPIO_Pin == SW2_Pin)	//SPI_TX
	{
		
	}
	else if (GPIO_Pin == ESP_IO21_Pin)	//SPI_TX
	{
		esp.flag_esp_tx = 0;
	}
	else if (GPIO_Pin == ESP_IO47_Pin) 	// WIFI_CONN
	{
		esp.flag_wifi_conn = 0;
	}
	else if (GPIO_Pin == ESP_IO48_Pin) 	// RX_READY
	{
		esp.flag_spi_rx_ready = 0;
	}
}

void HAL_GPIO_EXTI_Rising_Callback(uint16_t GPIO_Pin) 
{
	if (GPIO_Pin == ESP_IO21_Pin)	//SPI_TX
	{
		esp.flag_esp_tx = 1;
	}
	else if (GPIO_Pin == ESP_IO47_Pin) 	// WIFI_CONN
	{
		esp.flag_wifi_conn = 1;
	}
	else if (GPIO_Pin == ESP_IO48_Pin) 	// RX_BUSY
	{
		esp.flag_spi_rx_ready = 1;
	}
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if(htim->Instance == htim2.Instance)
	{
		if (system.state == SYSTEM_BUSY)
		{
			System_Busy_Timer_Callback ();
		}
		else if (system.state == SYSTEM_IDLE)
		{
			System_Idle_Timer_Callback ();
		}

#if (WATCH_DOG_ON == 1)
	HAL_IWDG_Refresh(&hiwdg);
#endif

	}
}

//---------------------------------------------------------------------------------------------------------------------------------------------
void System_Busy_Timer_Callback (void)
{
	if (system.flag_fifo_sync == 0)
	{
		system.count_fifo_sync++;
		if (system.count_fifo_sync >= CNT_SYNC)
		{
//			if (fifo.can1_adc12.count >= CNT_SYNC && fifo.can2_imu[0].count >= CNT_SYNC && fifo.can2_imu[1].count >= CNT_SYNC)		
//			if (fifo.can2_imu[0].count >= CNT_SYNC && fifo.can2_imu[1].count >= CNT_SYNC && fifo.can2_imu[2].count >= CNT_SYNC && fifo.can2_imu[3].count >= CNT_SYNC
//				&& fifo.can2_imu[4].count >= CNT_SYNC && fifo.can2_imu[5].count >= CNT_SYNC && fifo.can2_imu[6].count >= CNT_SYNC && fifo.can2_imu[7].count >= CNT_SYNC)
//			if (fifo.can1_adc12.count >= CNT_SYNC
//				&& fifo.can2_imu[0].count >= CNT_SYNC && fifo.can2_imu[1].count >= CNT_SYNC && fifo.can2_imu[2].count >= CNT_SYNC && fifo.can2_imu[3].count >= CNT_SYNC
//				&& fifo.can2_imu[4].count >= CNT_SYNC && fifo.can2_imu[5].count >= CNT_SYNC && fifo.can2_imu[6].count >= CNT_SYNC && fifo.can2_imu[7].count >= CNT_SYNC)
//			{
//				FIFO_Init(&fifo.can1_adc12);
//	            FIFO_Init(&fifo.can2_imu[0]);
//	            FIFO_Init(&fifo.can2_imu[1]);
//				FIFO_Init(&fifo.can2_imu[2]);
//				FIFO_Init(&fifo.can2_imu[3]);
//				FIFO_Init(&fifo.can2_imu[4]);
//				FIFO_Init(&fifo.can2_imu[5]);
//				FIFO_Init(&fifo.can2_imu[6]);
//				FIFO_Init(&fifo.can2_imu[7]);
//				system.flag_fifo_sync = 1;
//				Timer_Stop();
//			}

//			if (fifo.can1_skku.count >= CNT_SYNC && fifo.can2_ajou_flex.count >= CNT_SYNC)		
//			{
//				FIFO_Init(&fifo.can1_skku);
//	            FIFO_Init(&fifo.can2_ajou_flex);
//				system.flag_fifo_sync = 1;
//				Timer_Stop();
//			}

//			if (fifo.can1_skku.count >= CNT_SYNC && fifo.can2_adc12.count >= CNT_SYNC)		
//			{
//				FIFO_Init(&fifo.can1_skku);
//	            FIFO_Init(&fifo.can2_adc12);
//				system.flag_fifo_sync = 1;
//				Timer_Stop();
//			}

			if (fifo.can1_skku.count >= CNT_SYNC)		
			{
				FIFO_Init(&fifo.can1_skku);
				system.flag_fifo_sync = 1;
				Timer_Stop();
			}
			
			else
			{
//				static uint32_t debug_counter = 0;
//				if (debug_counter % 10 == 0)
//				{
//					printf("can1_adc12: h=%lu, t=%lu, can2_imu1: h=%lu, t=%lu, can2_imu2: h=%lu, t=%lu\r\n", 
//					fifo.can1_adc12.head, fifo.can1_adc12.tail, fifo.can2_imu1.head, fifo.can2_imu1.tail, fifo.can2_imu2.head, fifo.can2_imu2.tail);
//				}
//				debug_counter++;
//				if (debug_counter == 10000)
//				{
//					debug_counter = 0;
//				}
			}
		}
	}
	else if (system.flag_fifo_sync == 1)
	{
		system.count_fifo++;
		if (system.count_fifo == CNT_AVG)
		{
//			if (fifo.can1_adc12.count >= CNT_AVG && fifo.can2_imu[0].count >= CNT_AVG && fifo.can2_imu[1].count >= CNT_AVG)
//			if (fifo.can2_imu[0].count >= CNT_AVG && fifo.can2_imu[1].count >= CNT_AVG && fifo.can2_imu[2].count >= CNT_AVG && fifo.can2_imu[3].count >= CNT_AVG
//				&& fifo.can2_imu[4].count >= CNT_AVG && fifo.can2_imu[CNT_AVG].count >= CNT_AVG && fifo.can2_imu[6].count >= CNT_AVG && fifo.can2_imu[7].count >= CNT_AVG)
//			if (fifo.can1_adc12.count >= CNT_AVG
//				&& fifo.can2_imu[0].count >= CNT_AVG && fifo.can2_imu[1].count >= CNT_AVG && fifo.can2_imu[2].count >= CNT_AVG && fifo.can2_imu[3].count >= CNT_AVG
//				&& fifo.can2_imu[4].count >= CNT_AVG && fifo.can2_imu[5].count >= CNT_AVG && fifo.can2_imu[6].count >= CNT_AVG && fifo.can2_imu[7].count >= CNT_AVG)
//			if (fifo.can1_skku.count >= CNT_AVG && fifo.can2_ajou_flex.count >= CNT_AVG)
//			{
//	            Process_100Hz(); 
//				Process_100Hz_1();
//				Process_100Hz_2();
//	        }

//			Process_100Hz_2();
			system.count_fifo = 0;
		}
		Process_100Hz_3();
//		Process_100Hz_4();
	}
	
//	if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &fdcan1_header.tx, (uint8_t*)&data_ads.data_uint16[0])!= HAL_OK)
//		Error_Handler();

//	static uint32_t debug_counter = 0;
//	if (debug_counter % 10 == 0)
//	{
//		printf("can1_adc12: h=%lu, t=%lu, can2_imu1: h=%lu, t=%lu, can2_imu2: h=%lu, t=%lu\r\n", 
//		fifo.can1_adc12.head, fifo.can1_adc12.tail, fifo.can2_imu1.head, fifo.can2_imu1.tail, fifo.can2_imu2.head, fifo.can2_imu2.tail);
//	}
//	debug_counter++;
//	if (debug_counter == 10000)
//	{
//		debug_counter = 0;
//	}
}

void System_Idle_Timer_Callback (void)
{
//	system.flag_display = 0;
}

void Param_Question(void)
{
//	exp_param.th_adc12[0] = 1500;
//	exp_param.th_adc12[3] = 1500;
//  	exp_param.th_imu1_rpy[0] = 230.0f;
//	exp_param.th_imu2_rpy[0] = 230.0f;
//	exp_param.set_pwm = 250;

    char line[64];
    uint8_t qna = 0;

	printf("System Parameter Setup! - Current settings:\r\n");
	printf("th_adc12 [0] = %u, [1] = %u, [2] = %u, [3] = %u\r\n",
	       exp_param.th_adc12[0], exp_param.th_adc12[1], exp_param.th_adc12[2], exp_param.th_adc12[3]);
	printf("th_imu1_rpy [0] = %.2f, [1] = %.2f, [2] = %.2f\r\n",
	       exp_param.th_imu1_rpy[0], exp_param.th_imu1_rpy[1], exp_param.th_imu1_rpy[2]);
	printf("th_imu2_rpy [0] = %.2f, [1] = %.2f, [2] = %.2f\r\n",
	       exp_param.th_imu2_rpy[0], exp_param.th_imu2_rpy[1], exp_param.th_imu2_rpy[2]);
	printf("set_temp = %.2f\r\n", exp_param.set_temp);

    do {
        printf("Select: 1. th_adc12, 2. th_imu1_rpy, 3. th_imu2_rpy, 4. set_pwm, 5. setup end\r\n");
		scanf("%hhu", &qna);
//		while (getchar() != '\n');
//        fgets(line, sizeof(line), stdin);
//        sscanf(line, "%hhu", &qna);

        if (qna == 1)
		{
            printf("Input 4 ADC thresholds th_adc12[4], 0~4096:\r\n");
			
			scanf("%hu %hu %hu %hu", &exp_param.th_adc12[0], &exp_param.th_adc12[1],  &exp_param.th_adc12[2], &exp_param.th_adc12[3]);
//			while (getchar() != '\n');
//            fgets(line, sizeof(line), stdin);
//            sscanf(line, "%hu %hu %hu %hu", &exp_param.th_adc12[0], &exp_param.th_adc12[1],  &exp_param.th_adc12[2], &exp_param.th_adc12[3]);
			
	        printf("%u %u %u %u\r\n", exp_param.th_adc12[0], exp_param.th_adc12[1],  exp_param.th_adc12[2], exp_param.th_adc12[3]);
        }
        else if (qna == 2)
		{
            printf("Input th_imu1_rpy[3] (float):\r\n");
			
			scanf("%f %f %f", &exp_param.th_imu1_rpy[0], &exp_param.th_imu1_rpy[1],  &exp_param.th_imu1_rpy[2]);
//			while (getchar() != '\n');
//            fgets(line, sizeof(line), stdin);
//            sscanf(line, "%f %f %f", &exp_param.th_imu1_rpy[0], &exp_param.th_imu1_rpy[1], &exp_param.th_imu1_rpy[2]);
			
	        printf("%f %f %f\r\n", exp_param.th_imu1_rpy[0], exp_param.th_imu1_rpy[1],  exp_param.th_imu1_rpy[2]);
        }
        else if (qna == 3)
		{
            printf("Input th_imu2_rpy[3] (float):\r\n");
			
			scanf("%f %f %f", &exp_param.th_imu2_rpy[0], &exp_param.th_imu2_rpy[1],  &exp_param.th_imu2_rpy[2]);
//			while (getchar() != '\n');
//            fgets(line, sizeof(line), stdin);
//            sscanf(line, "%f %f %f", &exp_param.th_imu2_rpy[0], &exp_param.th_imu2_rpy[1], &exp_param.th_imu2_rpy[2]);
			
	        printf("%f %f %f\r\n", exp_param.th_imu2_rpy[0], exp_param.th_imu2_rpy[1],  exp_param.th_imu2_rpy[2]);
        }
        else if (qna == 4)
		{
            printf("Input set_temp (float):\r\n");

			scanf("%f", &exp_param.set_temp);
//			while (getchar() != '\n');
//            fgets(line, sizeof(line), stdin);
//            sscanf(line, "%hhu", &exp_param.set_pwm);
			
	        printf("%f\r\n", exp_param.set_temp);
        }
    } while (qna <= 4);

    printf("Setup end\r\n");
}

void System_Control(void)
{
	int qna = 0;
	static uint16_t count_invalid = 0;

	if (system.state == SYSTEM_BUSY)
    {
        if (system.flag_display == 0)
        {
            printf("System is running. Enter 2 to Stop:\r\n");
            system.flag_display = 1;
        }

//        scanf("%hhu", &qna);
//        printf("Input: %d\r\n", qna);

		qna = Debug_GetChar_NonBlocking_Num();
		if (qna < 0) return;
		
        if (qna == 2)
        {
            printf("System Stop!\r\n");
            system.state = SYSTEM_STOP;
        }
        return;
    }

    if (system.state == SYSTEM_IDLE)
    {
		if (system.flag_display == 0)
		{
			printf("Select Operation!\r\n");
			printf("1. Go, 2. Stop, 3. Param Setup\r\n");
			system.flag_display = 1;
		}
		
		qna = Debug_GetChar_NonBlocking_Num();
		if (qna < 0) return;
		
	    switch (qna)
		{
	        case 1:
	            printf("System Go!\r\n");
	            system.state = SYSTEM_GO;
			
				GPIO_WRITE_0(CAN2_SYNC_GPIO_Port, CAN2_SYNC_Pin);
			  	HAL_Delay(5);
				GPIO_WRITE_1(CAN2_SYNC_GPIO_Port, CAN2_SYNC_Pin);
				HAL_Delay(100);
	            break;
	        case 2:
	            printf("System Stop!\r\n");
	            system.state = SYSTEM_STOP;
	            break;
	        case 3:
				Param_Question ();
	            system.state = SYSTEM_STOP;
	            break;
	        default:
	            printf("Invalid input %u. Please try again.\r\n", count_invalid);
				
				count_invalid++;
				if (count_invalid == 5)
				{
					printf("Reset!\r\n");
					NVIC_SystemReset();
				}
				system.flag_display = 0;
	            break;
	    }
    }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
//	exp_param.th_adc12[0] = 0;
//	exp_param.th_adc12[3] = 0;
//  	exp_param.th_imu1_rpy[0] = 220.0f;
//	exp_param.th_imu2_rpy[0] = 220.0f;
////	exp_param.set_temp = 50*4;
//	exp_param.set_temp = 50.0f;

//250728
	exp_param.th_adc12[0] = 1000;
	exp_param.th_adc12[3] = 1000;
	exp_param.th_imu1_rpy[0] = 150.0f;
	exp_param.th_imu2_rpy[0] = 150.0f;
//  exp_param.set_temp = 50*4;
	exp_param.set_temp = 50.0f;

	esp.spi_tx.struc.header[0] = 0xef;
  	esp.spi_tx.struc.header[1] = 0xef;
	esp.spi_tx.struc.header[2] = 0xef;
	esp.spi_tx.struc.header[3] = 0x00;

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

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
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_FDCAN1_Init();
  MX_FDCAN2_Init();
  MX_I2C4_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM15_Init();
  MX_USART3_UART_Init();
  MX_TIM5_Init();
  MX_TIM8_Init();
  MX_SPI1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
	setbuf(stdin, NULL);
    setvbuf(stdout, NULL, _IONBF, 0);
	setvbuf(stderr, NULL, _IONBF, 0);
  RegisterErrorCallback(MyErrorCallback);
//  RegisterErrorCallback(MyErrorCallback_Msg);
//  RegisterErrorCallback(MyErrorCallback_Code_Msg);
  LogFifo_Init();
  DWT_Init();
  
  	GPIO_WRITE_1(ESP_EN_GPIO_Port, ESP_EN_Pin);
//	esp.flag_spi_tx = 1;
	
//	Param_Question ();

	GPIO_WRITE_0(CAN2_SYNC_GPIO_Port, CAN2_SYNC_Pin);
  	HAL_Delay(5);
	GPIO_WRITE_1(CAN2_SYNC_GPIO_Port, CAN2_SYNC_Pin);
	HAL_Delay(100);

	GPIO_WRITE_0(CAN1_STB_GPIO_Port, CAN1_STB_Pin);
	GPIO_WRITE_0(CAN2_STB_GPIO_Port, CAN2_STB_Pin);
	FDCAN_Init();

	system.state = SYSTEM_INIT;

#if (WATCH_DOG_ON == 1)
	HAL_IWDG_Refresh(&hiwdg);
#endif

	ESP_Flags_Init();

	HAL_TIM_Base_Start_IT(&htim2);
	printf("%d Hz timer start\r\n", SYS_FREQ);
		
	Timer_Start();
	system.state = SYSTEM_BUSY;
//  	system.state = SYSTEM_STOP;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
  	System_Control ();
	
  	if (system.state == SYSTEM_GO)
  	{
		system.state = SYSTEM_BUSY;
		system.flag_display = 0;
  	}
	else if (system.state == SYSTEM_STOP)
	{
		system.state = SYSTEM_IDLE;
		system.flag_display = 0;
	}

    if (esp.flag_stm_tx_ready)
    {
        esp.flag_stm_tx_ready = 0;
        ESP_SPI_Tx();
    }
	
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	Log_Task();
	Log_Task_Raw();
	__WFI();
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
  HAL_PWREx_ConfigSupply(PWR_DIRECT_SMPS_SUPPLY);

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
  RCC_OscInitStruct.PLL.PLLM = 3;
  RCC_OscInitStruct.PLL.PLLN = 62;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 4096;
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

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV16;
  hadc1.Init.Resolution = ADC_RESOLUTION_16B;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 6;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T8_TRGO;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DMA_CIRCULAR;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
  hadc1.Init.OversamplingMode = ENABLE;
  hadc1.Init.Oversampling.Ratio = 16;
  hadc1.Init.Oversampling.RightBitShift = ADC_RIGHTBITSHIFT_4;
  hadc1.Init.Oversampling.TriggeredMode = ADC_TRIGGEREDMODE_SINGLE_TRIGGER;
  hadc1.Init.Oversampling.OversamplingStopReset = ADC_REGOVERSAMPLING_CONTINUED_MODE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_10;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_64CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  sConfig.OffsetSignedSaturation = DISABLE;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_11;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_16;
  sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_8;
  sConfig.Rank = ADC_REGULAR_RANK_4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_9;
  sConfig.Rank = ADC_REGULAR_RANK_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = ADC_REGULAR_RANK_6;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief FDCAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN1_Init(void)
{

  /* USER CODE BEGIN FDCAN1_Init 0 */

  /* USER CODE END FDCAN1_Init 0 */

  /* USER CODE BEGIN FDCAN1_Init 1 */

  /* USER CODE END FDCAN1_Init 1 */
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_FD_NO_BRS;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = DISABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 5;
  hfdcan1.Init.NominalSyncJumpWidth = 3;
  hfdcan1.Init.NominalTimeSeg1 = 21;
  hfdcan1.Init.NominalTimeSeg2 = 3;
  hfdcan1.Init.DataPrescaler = 5;
  hfdcan1.Init.DataSyncJumpWidth = 3;
  hfdcan1.Init.DataTimeSeg1 = 21;
  hfdcan1.Init.DataTimeSeg2 = 3;
  hfdcan1.Init.MessageRAMOffset = 0;
  hfdcan1.Init.StdFiltersNbr = 2;
  hfdcan1.Init.ExtFiltersNbr = 0;
  hfdcan1.Init.RxFifo0ElmtsNbr = 15;
  hfdcan1.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_24;
  hfdcan1.Init.RxFifo1ElmtsNbr = 0;
  hfdcan1.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan1.Init.RxBuffersNbr = 0;
  hfdcan1.Init.RxBufferSize = FDCAN_DATA_BYTES_8;
  hfdcan1.Init.TxEventsNbr = 0;
  hfdcan1.Init.TxBuffersNbr = 0;
  hfdcan1.Init.TxFifoQueueElmtsNbr = 32;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  hfdcan1.Init.TxElmtSize = FDCAN_DATA_BYTES_8;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN1_Init 2 */

  /* USER CODE END FDCAN1_Init 2 */

}

/**
  * @brief FDCAN2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN2_Init(void)
{

  /* USER CODE BEGIN FDCAN2_Init 0 */
//  hfdcan2.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan2.Init.FrameFormat = FDCAN_FRAME_FD_NO_BRS;

  /* USER CODE END FDCAN2_Init 0 */

  /* USER CODE BEGIN FDCAN2_Init 1 */

  /* USER CODE END FDCAN2_Init 1 */
  hfdcan2.Instance = FDCAN2;
  hfdcan2.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan2.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan2.Init.AutoRetransmission = DISABLE;
  hfdcan2.Init.TransmitPause = DISABLE;
  hfdcan2.Init.ProtocolException = DISABLE;
  hfdcan2.Init.NominalPrescaler = 5;
  hfdcan2.Init.NominalSyncJumpWidth = 3;
  hfdcan2.Init.NominalTimeSeg1 = 21;
  hfdcan2.Init.NominalTimeSeg2 = 3;
  hfdcan2.Init.DataPrescaler = 5;
  hfdcan2.Init.DataSyncJumpWidth = 3;
  hfdcan2.Init.DataTimeSeg1 = 21;
  hfdcan2.Init.DataTimeSeg2 = 3;
  hfdcan2.Init.MessageRAMOffset = 344;
  hfdcan2.Init.StdFiltersNbr = 1;
  hfdcan2.Init.ExtFiltersNbr = 0;
  hfdcan2.Init.RxFifo0ElmtsNbr = 16;
  hfdcan2.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan2.Init.RxFifo1ElmtsNbr = 0;
  hfdcan2.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan2.Init.RxBuffersNbr = 0;
  hfdcan2.Init.RxBufferSize = FDCAN_DATA_BYTES_8;
  hfdcan2.Init.TxEventsNbr = 0;
  hfdcan2.Init.TxBuffersNbr = 0;
  hfdcan2.Init.TxFifoQueueElmtsNbr = 32;
  hfdcan2.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  hfdcan2.Init.TxElmtSize = FDCAN_DATA_BYTES_8;
  if (HAL_FDCAN_Init(&hfdcan2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN2_Init 2 */

  /* USER CODE END FDCAN2_Init 2 */

}

/**
  * @brief I2C4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C4_Init(void)
{

  /* USER CODE BEGIN I2C4_Init 0 */

  /* USER CODE END I2C4_Init 0 */

  /* USER CODE BEGIN I2C4_Init 1 */

  /* USER CODE END I2C4_Init 1 */
  hi2c4.Instance = I2C4;
  hi2c4.Init.Timing = 0x80100780;
  hi2c4.Init.OwnAddress1 = 0;
  hi2c4.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c4.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c4.Init.OwnAddress2 = 0;
  hi2c4.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c4.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c4.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c4) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c4, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c4, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C4_Init 2 */

  /* USER CODE END I2C4_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 0x0;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  hspi1.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi1.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi1.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi1.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi1.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi1.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */
//  htim2.Init.Period = 2000-1;   //2ms, 500Hz
//  htim2.Init.Period = 10000-1;  //10ms, 100Hz
  htim2.Init.Period = (1000000/sys_freq)-1;

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 50-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 100-1;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 50-1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 100-1;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 50-1;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 100-1;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 500-1;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 1000-1;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim5, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */
  HAL_TIM_MspPostInit(&htim5);

}

/**
  * @brief TIM8 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 250-1;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 10000-1;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim8, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */

}

/**
  * @brief TIM15 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM15_Init(void)
{

  /* USER CODE BEGIN TIM15_Init 0 */

  /* USER CODE END TIM15_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM15_Init 1 */

  /* USER CODE END TIM15_Init 1 */
  htim15.Instance = TIM15;
  htim15.Init.Prescaler = 500-1;
  htim15.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim15.Init.Period = 1000-1;
  htim15.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim15.Init.RepetitionCounter = 0;
  htim15.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim15) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim15, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim15, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM15_Init 2 */

  /* USER CODE END TIM15_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 921600;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart3, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart3, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
  /* DMA1_Stream3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(ESP_CS_GPIO_Port, ESP_CS_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, CAN2_STB_Pin|CAN2_DIR_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, CAN2_RESET_Pin|CAN2_SYNC_Pin|CAN1_DIR_Pin|LED1_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, CAN1_RESET_Pin|CAN1_SYNC_Pin|CAN1_STB_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : SW_Pin ALERT_Pin */
  GPIO_InitStruct.Pin = SW_Pin|ALERT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : ESP_CS_Pin CAN2_RESET_Pin CAN2_SYNC_Pin CAN1_DIR_Pin
                           LED1_Pin */
  GPIO_InitStruct.Pin = ESP_CS_Pin|CAN2_RESET_Pin|CAN2_SYNC_Pin|CAN1_DIR_Pin
                          |LED1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : ESP_GPIO0_Pin */
  GPIO_InitStruct.Pin = ESP_GPIO0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(ESP_GPIO0_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : ESP_GPIO1_Pin */
  GPIO_InitStruct.Pin = ESP_GPIO1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(ESP_GPIO1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : CAN2_STB_Pin CAN2_DIR_Pin */
  GPIO_InitStruct.Pin = CAN2_STB_Pin|CAN2_DIR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : CAN1_RESET_Pin CAN1_SYNC_Pin CAN1_STB_Pin */
  GPIO_InitStruct.Pin = CAN1_RESET_Pin|CAN1_SYNC_Pin|CAN1_STB_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : LED2_Pin */
  GPIO_InitStruct.Pin = LED2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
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
