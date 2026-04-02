#include <stdio.h>
#include <string.h>

//#include "main.h"
#include "can_fifo.h"
#include "fdcan.h"

//FDCAN_TxHeaderTypeDef can1_tx_header;
extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;

static void FDCAN_Config_RX(FDCAN_HandleTypeDef* hfdcan, uint32_t *add_list, uint16_t add_list_size);
static void FDCAN_Config_RX_range(FDCAN_HandleTypeDef* hfdcan, uint32_t add_range1, uint32_t add_range2);
static void FDCAN_Config_TX_TDC(FDCAN_HandleTypeDef *hfdcan);

//---------------------------------------------------------------------------------------------------------------------------------------------
//seungchan.2025.07.03 :  Tx 예제
//FDCAN_TxHeaderTypeDef tx_header;
//FDCAN_Config_TX(&tx_header, 0x400, FDCAN_DLC_BYTES_64);
//if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, buf_can1_pid.u8) != HAL_OK)
//{
//	Error_Handler();
//}

void FDCAN_Init(void)
{
//    uint32_t rx_id_can1[] = {CAN_RXID_ADC, CAN_RXID_CTRL};
//	FDCAN_Config_RX(&hfdcan1, rx_id_can1, CAN1_RXADD_N);

//	uint32_t rx_id_can1[] = {CAN_RXID_ADC};
//	FDCAN_Config_RX(&hfdcan1, rx_id_can1, 1);

	FDCAN_Config_RX_range(&hfdcan1, CAN1_RXID_SKKU_START, CAN1_RXID_SKKU_START+4);
	
//    FDCAN_Config_TX(&can1_tx_header, 0x100, FDCAN_DLC_BYTES_64);

//	FDCAN_Config_TX_TDC(&hfdcan1);
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
    {
        Error_Handler();
    }

//	uint32_t rx_id_can2[] = {CAN_RXID_ADC};
//    FDCAN_Config_RX(&hfdcan2, rx_id_can2, 1);

//	FDCAN_Config_RX_range(&hfdcan2, CAN2_RXID_AJOU_FLEX_START, CAN2_RXID_AJOU_FLEX_START+2);
	FDCAN_Config_RX_range(&hfdcan2, CAN2_RXID_IMU_START, CAN2_RXID_IMU_START+N_CAN_IMU-1);

//    FDCAN_Config_TX(&tx_header, 0x400, FDCAN_DLC_BYTES_8);

//	FDCAN_Config_TX_TDC(&hfdcan2);
    if (HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
    {
        Error_Handler();
    }

// ★ 인터럽트 라인 매핑 + 알림 활성화
//	HAL_FDCAN_ConfigInterruptLines(&hfdcan2, FDCAN_IT_GROUP_RX_FIFO0, FDCAN_INTERRUPT_LINE_0);
//	HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_FULL | FDCAN_IT_RX_FIFO0_OVERFLOW, 0);
}

void FDCAN_Config_TX(FDCAN_TxHeaderTypeDef *fdcan_tx_header, uint32_t tx_add, uint32_t tx_byte)
{
	/* Prepare Tx Header */
	fdcan_tx_header->Identifier = tx_add;
	fdcan_tx_header->IdType = FDCAN_STANDARD_ID;
	fdcan_tx_header->TxFrameType = FDCAN_DATA_FRAME;
	fdcan_tx_header->DataLength = tx_byte;
	fdcan_tx_header->ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	fdcan_tx_header->BitRateSwitch = FDCAN_BRS_OFF;
	fdcan_tx_header->FDFormat = FDCAN_FD_CAN;
	fdcan_tx_header->TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	fdcan_tx_header->MessageMarker = 0;
}

static void FDCAN_Config_RX(FDCAN_HandleTypeDef* hfdcan, uint32_t *add_list, uint16_t add_list_size)
{
    FDCAN_FilterTypeDef sFilterConfig;

	for (uint8_t i=0; i<add_list_size; i++)
	{
	    sFilterConfig.IdType = FDCAN_STANDARD_ID;
	    sFilterConfig.FilterIndex = i;
	    sFilterConfig.FilterType = FDCAN_FILTER_MASK;
	    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
	    sFilterConfig.FilterID1 = add_list[i];
	    sFilterConfig.FilterID2 = 0x7FF;
	    if (HAL_FDCAN_ConfigFilter(hfdcan, &sFilterConfig) != HAL_OK)
		{
	        Error_Handler();
	    }
	}

    if (HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK)
	{
        Error_Handler();
    }

    if (HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
	{
        Error_Handler();
    }
}

static void FDCAN_Config_RX_range(FDCAN_HandleTypeDef* hfdcan, uint32_t add_range1, uint32_t add_range2)
{
    FDCAN_FilterTypeDef sFilterConfig;

    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_RANGE;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilterConfig.FilterID1 = add_range1;
    sFilterConfig.FilterID2 = add_range2;
    if (HAL_FDCAN_ConfigFilter(hfdcan, &sFilterConfig) != HAL_OK)
	{
        Error_Handler();
    }

    if (HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK)
	{
        Error_Handler();
    }

    if (HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
	{
        Error_Handler();
    }
}

static void FDCAN_Config_TX_TDC(FDCAN_HandleTypeDef *hfdcan)
{
/* Configure and enable Tx Delay Compensation, required for BRS mode.
TdcOffset default recommended value: DataTimeSeg1 * DataPrescaler
TdcFilter default recommended value: 0 */
	uint32_t tdcOffset = hfdcan->Init.DataPrescaler * hfdcan->Init.DataTimeSeg1;
	if (HAL_FDCAN_ConfigTxDelayCompensation(hfdcan, tdcOffset, 0) != HAL_OK)
	{
		Error_Handler();
	}
	if (HAL_FDCAN_EnableTxDelayCompensation(hfdcan) != HAL_OK)
	{
		Error_Handler();
	}
}

// STM32H5 FDCAN Timing Calc. Func.
//	float fdcanclk_mhz = 120.0f; // FDCAN(MHz)
//	float nominal_bitrate_kbps = 1000.0f; //(kbps)
//	float data_bitrate_kbps = 1000.0f; //(kbps)
//  if (CalculateFDCANTiming(fdcanclk_mhz, nominal_bitrate_kbps, data_bitrate_kbps, &hfdcan1.Init) != 0) {
//      Error_Handler();
//  }
int32_t CalculateFDCANTiming(float fdcanclk_mhz, float nominal_bitrate_kbps, float data_bitrate_kbps, FDCAN_InitTypeDef *init)
{
    if (fdcanclk_mhz <= 0.0f || nominal_bitrate_kbps <= 0.0f || data_bitrate_kbps <= 0.0f || init == NULL) {
        return -1;
    }

    float fdcanclk_hz = fdcanclk_mhz * 1e6;

    float nominal_bit_time = 1.0f / (nominal_bitrate_kbps * 1e3);
    uint32_t nominal_tq = 16; // �������� TQ �� (16~32 ���̿��� ����)
    float nominal_tq_time = nominal_bit_time / nominal_tq;
    uint32_t nominal_prescaler = (uint32_t)(fdcanclk_hz * nominal_tq_time + 0.5f); // �ݿø�
    if (nominal_prescaler < 1 || nominal_prescaler > 512) {
        return -1;
    }

    float actual_nominal_tq_time = (float)nominal_prescaler / fdcanclk_hz;
    uint32_t total_nominal_tq = (uint32_t)(nominal_bit_time / actual_nominal_tq_time + 0.5f); // �ݿø�
    if (total_nominal_tq < 8 || total_nominal_tq > 128) {
        return -1;
    }

    init->NominalPrescaler = nominal_prescaler;
    init->NominalTimeSeg1 = (uint32_t)(total_nominal_tq * 0.875) - 1; // ���� ����Ʈ 87.5%
    init->NominalTimeSeg2 = total_nominal_tq - init->NominalTimeSeg1 - 1;
    init->NominalSyncJumpWidth = init->NominalTimeSeg2; // SJW = TSeg2
    if (init->NominalSyncJumpWidth < 1) {
        init->NominalSyncJumpWidth = 1;
    }

    if (data_bitrate_kbps > 8000) {
        data_bitrate_kbps = 8000;
    }
    float data_bit_time = 1.0f / (data_bitrate_kbps * 1e3);
    uint32_t data_tq = 16; // �������� TQ ��
    float data_tq_time = data_bit_time / data_tq;
    uint32_t data_prescaler = (uint32_t)(fdcanclk_hz * data_tq_time + 0.5f); // �ݿø�
    if (data_prescaler < 1 || data_prescaler > 32) {
        return -1;
    }

    float actual_data_tq_time = (float)data_prescaler / fdcanclk_hz;
    uint32_t total_data_tq = (uint32_t)(data_bit_time / actual_data_tq_time + 0.5f); // �ݿø�
    if (total_data_tq < 8 || total_data_tq > 32) {
        return -1;
    }

    init->DataPrescaler = data_prescaler;
    init->DataTimeSeg1 = (uint32_t)(total_data_tq * 0.875) - 1; // ���� ����Ʈ 87.5%
    init->DataTimeSeg2 = total_data_tq - init->DataTimeSeg1 - 1;
    init->DataSyncJumpWidth = init->DataTimeSeg2; // SJW = TSeg2
    if (init->DataSyncJumpWidth < 1) {
        init->DataSyncJumpWidth = 1;
    }

    return 0;
}

