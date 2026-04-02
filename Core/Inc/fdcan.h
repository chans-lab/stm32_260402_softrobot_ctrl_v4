#ifndef __FDCAN_H
#define __FDCAN_H

#ifdef __cplusplus
	extern "C" {
#endif

#include <stdint.h>

//#include "stm32g4xx_hal.h"
#include "stm32h5xx_hal.h"
//#include "stm32h7xx_hal.h"
//#include "common_defs.h"

void CAN_Bridge_Init(void);

void FDCAN_Init(void);
void FDCAN_Config_TX(FDCAN_TxHeaderTypeDef *fdcan_tx_header, uint32_t tx_add, uint32_t tx_byte);
int32_t CalculateFDCANTiming(float fdcanclk_mhz, float nominal_bitrate_kbps, float data_bitrate_kbps, FDCAN_InitTypeDef *init);

#ifdef __cplusplus
	}
#endif

#endif /* __FDCAN_H */
