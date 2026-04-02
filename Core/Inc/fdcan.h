/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    fdcan.h
  * @brief   This file contains all the function prototypes for
  *          the fdcan.c file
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
#ifndef __FDCAN_H__
#define __FDCAN_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern FDCAN_HandleTypeDef hfdcan1;

extern FDCAN_HandleTypeDef hfdcan2;

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_FDCAN1_Init(void);
void MX_FDCAN2_Init(void);

/* USER CODE BEGIN Prototypes */
#define BSP_CAN_RX_BUF_SIZE  8U   /* 링버퍼 슬롯 수 (2의 거듭제곱) */
#define BSP_CAN_DATA_MAX     64U  /* FD 최대 페이로드 */

typedef struct {
    uint32_t id;
    uint32_t raw_dlc;              /* 진단용: rx_hdr.DataLength raw 값 */
    uint8_t  data[BSP_CAN_DATA_MAX];
    uint8_t  nbytes;
} BSP_CAN_Frame_t;

void BSP_CAN_Init(void);
void BSP_CAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan);
uint8_t BSP_CAN_Poll(BSP_CAN_Frame_t *out); /* main 루프에서 호출 — 1=frame available */
/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __FDCAN_H__ */

