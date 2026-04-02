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
#include "adc.h"
#include "dma.h"
#include "fdcan.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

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

/* USER CODE BEGIN PV */
System_Manager_t system;
Exp_Manager_t exp_param;
ESP_Manager_t esp;

uint32_t sys_freq = SYS_FREQ;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MPU_Config(void);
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

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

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
  MX_SPI1_Init();
  MX_USART2_UART_Init();
  MX_TIM8_Init();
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
  RCC_OscInitStruct.PLL.PLLN = 68;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 3;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 6144;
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
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_ADC|RCC_PERIPHCLK_FDCAN;
  PeriphClkInitStruct.PLL2.PLL2M = 2;
  PeriphClkInitStruct.PLL2.PLL2N = 16;
  PeriphClkInitStruct.PLL2.PLL2P = 2;
  PeriphClkInitStruct.PLL2.PLL2Q = 2;
  PeriphClkInitStruct.PLL2.PLL2R = 2;
  PeriphClkInitStruct.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_3;
  PeriphClkInitStruct.PLL2.PLL2VCOSEL = RCC_PLL2VCOWIDE;
  PeriphClkInitStruct.PLL2.PLL2FRACN = 0;
  PeriphClkInitStruct.FdcanClockSelection = RCC_FDCANCLKSOURCE_PLL2;
  PeriphClkInitStruct.AdcClockSelection = RCC_ADCCLKSOURCE_PLL2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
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
