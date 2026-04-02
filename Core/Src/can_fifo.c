#include <stdio.h>
#include <string.h>
#include <stddef.h>

#include "debug.h"
#include "fdcan.h"
#include "main.h"

#include "can_fifo.h"

extern FDCAN_HandleTypeDef hfdcan1;

extern Exp_Manager_t exp_param;
extern ESP_Manager_t esp;

// FIFO buffer
ADC12_Data_t buf_can2_adc[FIFO_SIZE];
IMU_Data_t buf_can2_imu[N_CAN_IMU][FIFO_SIZE];
skku_data_typedef buf_can1_skku[FIFO_SIZE];
ajou_flex_data_typedef buf_can2_ajou_flex[FIFO_SIZE];

CAN_FIFO_Manager_t fifo = {
	.can1_skku = {
        .buffer = buf_can1_skku,
        .sample_size = CAN1_SKKU_SAMPLE_SIZE,
        .max_samples = FIFO_SIZE,
        .head = 0,
        .tail = 0,
        .count = 0
    },
    .can2_ajou_flex = {
        .buffer = buf_can2_ajou_flex,
        .sample_size = CAN2_AJOU_FLEX_SAMPLE_SIZE,
        .max_samples = FIFO_SIZE,
        .head = 0,
        .tail = 0,
        .count = 0
    },
	.can2_adc12 = {
        .buffer = buf_can2_adc,
        .sample_size = CAN1_ADC_SAMPLE_SIZE,
        .max_samples = FIFO_SIZE,
        .head = 0,
        .tail = 0,
        .count = 0
    },
    .can2_imu = {
        [0] = {
            .buffer = buf_can2_imu[0],
            .sample_size = CAN2_IMU_SAMPLE_SIZE,
            .max_samples = FIFO_SIZE,
            .head = 0,
            .tail = 0,
            .count = 0
        },
        [1] = {
            .buffer = buf_can2_imu[1],
            .sample_size = CAN2_IMU_SAMPLE_SIZE,
            .max_samples = FIFO_SIZE,
            .head = 0,
            .tail = 0,
            .count = 0
        },
        [2] = {
            .buffer = buf_can2_imu[2],
            .sample_size = CAN2_IMU_SAMPLE_SIZE,
            .max_samples = FIFO_SIZE,
            .head = 0,
            .tail = 0,
            .count = 0
        },
        [3] = {
            .buffer = buf_can2_imu[3],
            .sample_size = CAN2_IMU_SAMPLE_SIZE,
            .max_samples = FIFO_SIZE,
            .head = 0,
            .tail = 0,
            .count = 0
        },
        [4] = {
            .buffer = buf_can2_imu[4],
            .sample_size = CAN2_IMU_SAMPLE_SIZE,
            .max_samples = FIFO_SIZE,
            .head = 0,
            .tail = 0,
            .count = 0
        },
        [5] = {
            .buffer = buf_can2_imu[5],
            .sample_size = CAN2_IMU_SAMPLE_SIZE,
            .max_samples = FIFO_SIZE,
            .head = 0,
            .tail = 0,
            .count = 0
        },
        [6] = {
            .buffer = buf_can2_imu[6],
            .sample_size = CAN2_IMU_SAMPLE_SIZE,
            .max_samples = FIFO_SIZE,
            .head = 0,
            .tail = 0,
            .count = 0
        },
        [7] = {
            .buffer = buf_can2_imu[7],
            .sample_size = CAN2_IMU_SAMPLE_SIZE,
            .max_samples = FIFO_SIZE,
            .head = 0,
            .tail = 0,
            .count = 0
        }
    },	
};

static inline void mean_u16(const uint16_t * __restrict data, uint32_t rows, uint32_t cols, uint16_t * __restrict mean);
static inline void mean_i16(const int16_t * __restrict data, uint32_t rows, uint32_t cols, int16_t * __restrict mean);
static inline void mean_f32(const float * __restrict data, uint32_t rows, uint32_t cols, float * __restrict out);

//---------------------------------------------------------------------------------------------------------------------------------------------
// rows × cols 인터리브된 버퍼(data)에서 채널별 평균을 구해 mean[cols]에 저장
static inline void mean_u16(const uint16_t * __restrict data, uint32_t rows, uint32_t cols, uint16_t * __restrict mean)
{
    // u16 × rows → 32비트 누적 (rows <= ~65535면 안전)
    uint32_t sum[cols];                      // C99 VLA (CubeIDE 기본 허용)
    for (uint32_t c = 0; c < cols; ++c) sum[c] = 0;

    for (uint32_t r = 0; r < rows; ++r)
	{
        const uint16_t *row = data + (size_t)r * cols;
        #pragma GCC ivdep
        for (uint32_t c = 0; c < cols; ++c)
		{
            sum[c] += row[c];
        }
    }

    for (uint32_t c = 0; c < cols; ++c)
	{
        mean[c] = (uint16_t)(sum[c] / rows);   // 내림
    }
//	printf("%.2f, %.2f, %.2f, %.2f\r\n", mean[0], mean[1], mean[2], mean[3]);
}

static inline void mean_i16(const int16_t * __restrict data, uint32_t rows, uint32_t cols, int16_t * __restrict mean)
{
    // s16 × rows → 32비트 누적 (rows <= ~65538면 안전)
    int32_t sum[cols];                       // C99 VLA
    for (uint32_t c = 0; c < cols; ++c)
		sum[c] = 0;

    for (uint32_t r = 0; r < rows; ++r)
	{
        const int16_t *row = data + (size_t)r * cols;
        #pragma GCC ivdep
        for (uint32_t c = 0; c < cols; ++c)
		{
            sum[c] += row[c];
        }
    }

    // 최근접 정수 반올림 + s16 포화
    const int32_t half = (int32_t)(rows / 2);
    for (uint32_t c = 0; c < cols; ++c)
	{
        const int32_t s = sum[c];
        int32_t q = (s >= 0) ? (s + half) / (int32_t)rows
                             : (s - half) / (int32_t)rows;
        if (q > INT16_MAX)
			q = INT16_MAX;
        if (q < INT16_MIN)
			q = INT16_MIN;
        mean[c] = (int16_t)q;
    }
//    printf("%.2f %.2f %.2f\r\n", mean[0], mean[1], mean[2]);
}

// 선택: 필요한 경우에만 double 누적을 켤 수 있게 스위치
// #define MEAN_F32_USE_DOUBLE_ACCUM 1
static inline void mean_f32(const float * __restrict data, uint32_t rows, uint32_t cols, float * __restrict out)
{
#if defined(MEAN_F32_USE_DOUBLE_ACCUM)
    // ⚠️ M33에선 double이 느림(소프트웨어). 정말 필요할 때만 켜세요.
    double sum_s[64];
    double *sum = (cols <= 64) ? sum_s
                               : (double*)__builtin_alloca(sizeof(double) * cols);
    for (uint32_t c = 0; c < cols; ++c)
		sum[c] = 0.0;

    #pragma GCC ivdep
    for (uint32_t r = 0; r < rows; ++r)
	{
        const float *row = data + (size_t)r * cols;
        for (uint32_t c = 0; c < cols; ++c)
		{
            sum[c] += (double)row[c];
        }
    }

    const double invN = 1.0 / (double)rows;
    for (uint32_t c = 0; c < cols; ++c)
	{
        out[c] = (float)(sum[c] * invN);
    }

#else
    // 빠른 경로: float 누적 + Neumaier 보상합(정밀도 개선, 연산량 작음)
    float sum_s[64], comp_s[64]; // comp: 보상항
    float *sum  = (cols <= 64) ? sum_s
                               : (float*)__builtin_alloca(sizeof(float) * cols);
    float *comp = (cols <= 64) ? comp_s
                               : (float*)__builtin_alloca(sizeof(float) * cols);

    for (uint32_t c = 0; c < cols; ++c)
	{
		sum[c] = 0.0f;
		comp[c] = 0.0f;
	}

    #pragma GCC ivdep
    for (uint32_t r = 0; r < rows; ++r)
	{
        const float *row = data + (size_t)r * cols;
        for (uint32_t c = 0; c < cols; ++c)
		{
            float t = row[c] - comp[c];
            float s = sum[c] + t;
            // Neumaier compensation
            comp[c] = (s - sum[c]) - t;
            sum[c]  = s;
        }
    }

    const float invN = 1.0f / (float)rows;
    for (uint32_t c = 0; c < cols; ++c)
	{
        out[c] = sum[c] * invN;
    }
//    printf("%.2f %.2f %.2f\r\n", out[0], out[1], out[2]);
#endif
}

//---------------------------------------------------------------------------------------------------------------------------------------------
void FIFO_Push(FIFO_t* fifo, void* data)
{
    if (FIFO_IsFull(fifo))
	{
        // �����÷ο� �� ���� ������ ������ �����
        fifo->tail = (fifo->tail + 1) % fifo->max_samples;
        fifo->count--;
    }
    memcpy((uint8_t*)fifo->buffer + fifo->head * fifo->sample_size, data, fifo->sample_size);
    fifo->head = (fifo->head + 1) % fifo->max_samples;
    fifo->count++;
}

bool FIFO_Pop(FIFO_t* fifo, void* data)
{
    if (FIFO_IsEmpty(fifo))
	{
        return false;
    }
    memcpy(data, (uint8_t*)fifo->buffer + fifo->tail * fifo->sample_size, fifo->sample_size);
    fifo->tail = (fifo->tail + 1) % fifo->max_samples;
    fifo->count--;
    return true;
}

bool FIFO_Pop_Multiple(FIFO_t* fifo, void* data_array, uint32_t num_samples)
{
    if (fifo->count < num_samples)
	{
        return false; // ��û�� ���� ������ �����Ͱ� ����
    }

    for (uint32_t i = 0; i < num_samples; i++)
	{
        memcpy((uint8_t*)data_array + i * fifo->sample_size,  (uint8_t*)fifo->buffer + fifo->tail * fifo->sample_size, fifo->sample_size);
        fifo->tail = (fifo->tail + 1) % fifo->max_samples;
        fifo->count--;
    }
    return true;
}

bool FIFO_IsFull(FIFO_t* fifo)
{
    return fifo->count >= fifo->max_samples;
}

bool FIFO_IsEmpty(FIFO_t* fifo)
{
    return fifo->count == 0;
}

void FIFO_Init(FIFO_t* fifo)
{
    fifo->head = 0;
    fifo->tail = 0;
    fifo->count = 0;
}

//---------------------------------------------------------------------------------------------------------------------------------------------
float temp_uint_to_float(uint16_t adc_val)
{
    float voltage = ((float)adc_val / 4095.0f) * 2.5f;
    float temp_c  = (voltage - 1.27f) / 0.005f;
    return temp_c;
}

uint16_t temp_float_to_uint(float temp_c)
{
    float voltage = (temp_c * 0.005f) + 1.27f;
    float adc_f = (voltage / 2.5f) * 4095.0f;
    if (adc_f < 0.0f) adc_f = 0.0f;
    if (adc_f > 4095.0f) adc_f = 4095.0f;

    return (uint16_t)(adc_f + 0.5f);
}

//---------------------------------------------------------------------------------------------------------------------------------------------
void Process_100Hz(void)
{
    static ADC12_Data_t adc_data[CNT_AVG];
	uint16_t adc12_avg[N_CH_ADC];
	
    static IMU_Data_t imu_data[N_CAN_IMU][CNT_AVG];
	int16_t imu_acc_avg[N_CAN_IMU][3], imu_gyr_avg[N_CAN_IMU][3];
	float imu_rpy_avg[N_CAN_IMU][3];
	
    if (FIFO_Pop_Multiple(&fifo.can2_adc12, adc_data, CNT_AVG))
	{
		mean_u16(&adc_data[0].ch[0], CNT_AVG, N_CH_ADC, adc12_avg);
    }
//
    if (FIFO_Pop_Multiple(&fifo.can2_imu[0], imu_data[0], CNT_AVG))
	{
		mean_i16(&imu_data[0][0].acc[0], CNT_AVG, 3, imu_acc_avg[0]);
		mean_i16(&imu_data[0][0].gyr[0], CNT_AVG, 3, imu_gyr_avg[0]);
		mean_f32(&imu_data[0][0].rpy[0], CNT_AVG, 3, imu_rpy_avg[0]);
	}
//
    if (FIFO_Pop_Multiple(&fifo.can2_imu[1], imu_data[1], CNT_AVG))
	{
		mean_i16(&imu_data[1][0].acc[0], CNT_AVG, 3, imu_acc_avg[1]);
		mean_i16(&imu_data[1][0].gyr[0], CNT_AVG, 3, imu_gyr_avg[1]);
		mean_f32(&imu_data[1][0].rpy[0], CNT_AVG, 3, imu_rpy_avg[1]);
    }
//
	if (FIFO_Pop_Multiple(&fifo.can2_imu[2], imu_data[2], CNT_AVG))
	{
		mean_i16(&imu_data[2][0].acc[0], CNT_AVG, 3, imu_acc_avg[2]);
		mean_i16(&imu_data[2][0].gyr[0], CNT_AVG, 3, imu_gyr_avg[2]);
		mean_f32(&imu_data[2][0].rpy[0], CNT_AVG, 3, imu_rpy_avg[2]);
    }
//
	if (FIFO_Pop_Multiple(&fifo.can2_imu[3], imu_data[3], CNT_AVG))
	{
		mean_i16(&imu_data[3][0].acc[0], CNT_AVG, 3, imu_acc_avg[3]);
		mean_i16(&imu_data[3][0].gyr[0], CNT_AVG, 3, imu_gyr_avg[3]);
		mean_f32(&imu_data[3][0].rpy[0], CNT_AVG, 3, imu_rpy_avg[3]);
    }

	Buf_FDCAN_Tx_Union_typedef buf_can1_pid = {.u8 = {0}};
//	adc12_avg[0] = 1600;
//	adc12_avg[3] = 1600;

//	if (imu_rpy_avg[0][0] < exp_param.th_imu1_rpy[0])
//	{
//		if ((adc12_avg[0] >= exp_param.th_adc12[0]) || (adc12_avg[3] >= exp_param.th_adc12[3]))
//		{
//			buf_can1_pid.struc.pid_enable[0] = 1;
//			buf_can1_pid.struc.pid_enable[1] = 1;
//			exp_param.state_temp = exp_param.set_temp;			
////			buf_can1_pid.struc.target_temp[0] = exp_param.state_temp;
//			buf_can1_pid.struc.target_temp[0] = temp_float_to_uint(exp_param.state_temp);
//			buf_can1_pid.struc.target_temp[1] = temp_float_to_uint(exp_param.state_temp);
//
////			printf("pwm on %.1f\r\n", exp_param.state_temp/4.0f);
//		}
//	} 
//	else {
//		buf_can1_pid.struc.pid_enable[0] = 1;
//		buf_can1_pid.struc.pid_enable[1] = 1;
//		exp_param.state_temp = 20.0f;		
////		buf_can1_pid.struc.target_temp[0] = exp_param.state_temp*4;
//		buf_can1_pid.struc.target_temp[0] = temp_float_to_uint(exp_param.state_temp);
//		buf_can1_pid.struc.target_temp[1] = temp_float_to_uint(exp_param.state_temp);
//
////		printf("pwm off\r\n");
//	}
//250728
	if (imu_rpy_avg[0][0] > exp_param.th_imu1_rpy[0])
	{
		if (adc12_avg[0] >= exp_param.th_adc12[0])
		{
			buf_can1_pid.struc.pid_enable[0] = 1;
			buf_can1_pid.struc.pid_enable[1] = 1;
			exp_param.state_temp = exp_param.set_temp;			
//			buf_can1_pid.struc.target_temp[0] = exp_param.state_temp;
			buf_can1_pid.struc.target_temp[0] = temp_float_to_uint(exp_param.state_temp);
			buf_can1_pid.struc.target_temp[1] = temp_float_to_uint(exp_param.state_temp);

//			printf("pwm on %.1f\r\n", exp_param.state_temp/4.0f);
		}
	} 
	else {
		buf_can1_pid.struc.pid_enable[0] = 1;
		buf_can1_pid.struc.pid_enable[1] = 1;
		exp_param.state_temp = 20.0f;		
//		buf_can1_pid.struc.target_temp[0] = exp_param.state_temp*4;
		buf_can1_pid.struc.target_temp[0] = temp_float_to_uint(exp_param.state_temp);
		buf_can1_pid.struc.target_temp[1] = temp_float_to_uint(exp_param.state_temp);

//		printf("pwm off\r\n");
	}

//	printf("temp %u %u, pwm %u %u, fan %u %u\r\n", 
//		exp_param.mon_temp[0], exp_param.mon_temp[1],
//		exp_param.mon_pwm[0], exp_param.mon_pwm[1],
//		exp_param.mon_fan[0], exp_param.mon_fan[1]);
	
//	printf("%u %u %u %u %.2f %.2f %.2f %.2f %.2f %u %u\r\n",
//		adc12_avg[0], adc12_avg[1], adc12_avg[2], adc12_avg[3],
//		imu_rpy_avg[N_CAN_IMU][0], imu_rpy_avg[N_CAN_IMU][0],
//		exp_param.set_temp, exp_param.state_temp,
//		temp_uint_to_float(exp_param.mon_temp[0]), exp_param.mon_pwm[0], exp_param.mon_fan[0]);

//	printf("%.2f %.2f %.2f %.2f %.2f %.2f %u %u %u %u\r\n",
//		imu_rpy_avg[N_CAN_IMU][0], imu_rpy_avg[N_CAN_IMU][0],
//		exp_param.set_temp, exp_param.state_temp,
//		temp_uint_to_float(exp_param.mon_temp[0]), temp_uint_to_float(exp_param.mon_temp[1]),
//		exp_param.mon_pwm[0], exp_param.mon_pwm[1],
//		exp_param.mon_fan[0], exp_param.mon_fan[1]);

//250730
//	printf("%.2f %.2f %.2f %.2f %u %u %u %u %u %u %u %u %u %u %u %u %u %u\r\n",
//		imu_rpy_avg[0][0], imu_rpy_avg[1][0], imu_rpy_avg[2][0], imu_rpy_avg[3][0],
//		adc12_avg[0], adc12_avg[1], adc12_avg[2], adc12_avg[3], adc12_avg[4], adc12_avg[5],adc12_avg[6],
//		adc12_avg[7], adc12_avg[8], adc12_avg[9], adc12_avg[10], adc12_avg[11], adc12_avg[12],adc12_avg[13]);
//250730
//	printf("%u %u %u %u %u %u %u %u %u %u %u %u %u %u\r\n",
//		adc12_avg[0], adc12_avg[1], adc12_avg[2], adc12_avg[3], adc12_avg[4], adc12_avg[5],adc12_avg[6],
//		adc12_avg[7], adc12_avg[8], adc12_avg[9], adc12_avg[10], adc12_avg[11], adc12_avg[12],adc12_avg[13]);

	FDCAN_TxHeaderTypeDef tx_header;
//	FDCAN_Config_TX(&tx_header, 0x400, FDCAN_DLC_BYTES_64);
//    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, buf_can1_pid.u8) != HAL_OK) {
//		Error_Handler();
//    }
	
//	CAN_Tot_TxData_union_t tx_union = {
//		.struc = {
//		    .adc12 = {adc12_avg[0], adc12_avg[1], adc12_avg[2], adc12_avg[3]},
//		    .imu1_acc = {imu_acc_avg[N_CAN_IMU][0], imu_acc_avg[N_CAN_IMU][1], imu_acc_avg[N_CAN_IMU][2]},
//			.imu1_gyr = {imu_gyr_avg[N_CAN_IMU][0], imu_gyr_avg[N_CAN_IMU][1], imu_rpy_avg[N_CAN_IMU][2]},
//			.imu1_rpy = {imu_rpy_avg[N_CAN_IMU][0], imu_rpy_avg[N_CAN_IMU][1], imu_rpy_avg[N_CAN_IMU][2]},
//		    .imu2_acc = {imu_acc_avg[N_CAN_IMU][0], imu_acc_avg[N_CAN_IMU][1], imu_acc_avg[N_CAN_IMU][2]},
//			.imu2_gyr = {imu_gyr_avg[N_CAN_IMU][0], imu_gyr_avg[N_CAN_IMU][1], imu_gyr_avg[N_CAN_IMU][2]},
//			.imu2_rpy = {imu_rpy_avg[N_CAN_IMU][0], imu_rpy_avg[N_CAN_IMU][1], imu_rpy_avg[N_CAN_IMU][2]},
//			.th_imu = exp_param.th_imu1_rpy[0],
//			.th_adc12 = exp_param.th_adc12[0],
//			.state_temp = exp_param.state_temp
//		}
//	};    
//    FDCAN_Config_TX(&tx_header, 0x100, FDCAN_DLC_BYTES_64);
//    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, tx_union.u8) != HAL_OK) {
//		Error_Handler();
//    }

//	CAN_Tot_TxData_union2_t tx_union2 = {
//		.struc = {
//		    .adc12 = {adc12_avg[0], adc12_avg[1], adc12_avg[2], adc12_avg[3]},
//			.imu1_rpy = {imu_rpy_avg[0][0], imu_rpy_avg[0][1], imu_rpy_avg[0][2]},
//			.imu2_rpy = {imu_rpy_avg[1][0], imu_rpy_avg[1][1], imu_rpy_avg[1][2]},
////			.ctrl_temp = {(float)(buf_can1_pid.struc.target_temp[2]/4.0f), (float)(buf_can1_pid.struc.target_temp[3]/4.0f)},
////			.ctrl_temp = {temp_uint_to_float(buf_can1_pid.struc.target_temp[0]), temp_uint_to_float(buf_can1_pid.struc.target_temp[1])},
//			.ctrl_temp = {exp_param.set_temp, exp_param.state_temp}, //250728
////			.mon_temp = {(float)(exp_param.mon_temp[2]/4.0f), (float)(exp_param.mon_temp[3]/4.0f)},
//			.mon_temp = {temp_uint_to_float(exp_param.mon_temp[0]), temp_uint_to_float(exp_param.mon_temp[1])},
//			.th_imu1 = exp_param.th_imu1_rpy[0],
//			.th_imu2 = exp_param.th_imu2_rpy[0],
//			.th_adc12 = exp_param.th_adc12[0],
//			.mon_pwm = {exp_param.mon_pwm[0], exp_param.mon_pwm[1]},
//			.mon_fan = {exp_param.mon_fan[0], exp_param.mon_fan[1]},
//			.reserved = {0}
//		}
//	}
//    FDCAN_Config_TX(&tx_header, 0x100, FDCAN_DLC_BYTES_64);
//    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, tx_union2.u8) != HAL_OK) {
//		Error_Handler();
//    }

//	float rel_deg[3];
//	rel_deg[0] = imu_rpy_avg[3][0] - imu_rpy_avg[2][0];
//	rel_deg[1] = imu_rpy_avg[2][0] - imu_rpy_avg[1][0];
//	rel_deg[2] = imu_rpy_avg[1][0] - imu_rpy_avg[0][0];
//	CAN_Tot_TxData_union3_t tx_union3 = {
//		.struc = {
//		    .adc12 = {adc12_avg[0], adc12_avg[1], adc12_avg[2], adc12_avg[3], adc12_avg[4], adc12_avg[5], adc12_avg[6],
//				adc12_avg[7], adc12_avg[8], adc12_avg[9], adc12_avg[10], adc12_avg[11], adc12_avg[12], adc12_avg[13]},
////			.imu = {imu_rpy_avg[0][0], imu_rpy_avg[1][0], imu_rpy_avg[2][0], imu_rpy_avg[3][0]},
//			.imu = {rel_deg[0], rel_deg[1], rel_deg[2], imu_rpy_avg[3][0]},
//			.reserved = {0}
//		}
//	};
//    FDCAN_Config_TX(&tx_header, 0x100, FDCAN_DLC_BYTES_64);
//    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, tx_union3.u8) != HAL_OK) {
//		Error_Handler();
//    }
	
//	HAL_IWDG_Refresh(&hiwdg);
}

void Process_100Hz_1(void)
{
	// 500 Hz로 들어온 샘플 5개씩 묶어 100 Hz마다 평균
	static skku_data_typedef		skku_buf[CNT_AVG];
	static ajou_flex_data_typedef	flex_buf[CNT_AVG];

	// 출력 평균 버퍼
	uint16_t skku_avg[N_CAN_SKKU] = {0};	 // SKKU: length 5개
	uint16_t flex_left_avg[4]	  = {0};
	uint16_t flex_right_avg[4]	  = {0};
	uint16_t flex_torque_avg[4]   = {0};

	// 1) SKKU 평균 (CAN1)
//	if (FIFO_Pop_Multiple(&fifo.can1_skku, skku_buf, CNT_AVG))
//	{
//		// skku_buf는 [rows=5][cols=N_CAN_SKKU] 꼴로 연속 저장되어 있음
//		// mean_u16은 (rows, cols) 행렬을 행주열 순서로 평균
//		mean_u16(&skku_buf[0].length[0], CNT_AVG, N_CAN_SKKU, skku_avg);
//	}

	// 2) AJOU FLEX 평균 (CAN2)
//	if (FIFO_Pop_Multiple(&fifo.can2_ajou_flex, flex_buf, CNT_AVG))
//	{
//		mean_u16(&flex_buf[0].left[0],	 CNT_AVG, 4, flex_left_avg);
//		mean_u16(&flex_buf[0].right[0],  CNT_AVG, 4, flex_right_avg);
//		mean_u16(&flex_buf[0].torque[0], CNT_AVG, 4, flex_torque_avg);
//	}

	FDCAN_TxHeaderTypeDef tx_header;
//	FDCAN_Config_TX(&tx_header, 0x400, FDCAN_DLC_BYTES_64);
//    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, buf_can1_pid.u8) != HAL_OK) {
//		Error_Handler();
//    }
//	HAL_IWDG_Refresh(&hiwdg);
}

//251028 bionic
void Process_100Hz_2(void)
{
    static ADC12_Data_t data_adc;
	static IMU_Data_t data_imu[N_CAN_IMU];

	// 1) ADC가 먼저 들어오면 그걸 하나 꺼내 처리하고 종료
    FIFO_Pop(&fifo.can2_adc12, &data_adc);

    // 2) 아니면 IMU 0~7 중에서 먼저 들어온 걸 하나 꺼내고 종료
    for (int i = 0; i < N_CAN_IMU; ++i)
    {
        FIFO_Pop(&fifo.can2_imu[i], &data_imu[i]);
    }

	printf("%u %u %u %u %u %u %u %u %u %u %u %u %u %u %.2f %.2f %.2f %.2f %.2f %.2f\r\n",
		data_adc.ch[0], data_adc.ch[1], data_adc.ch[2], data_adc.ch[3], data_adc.ch[4], data_adc.ch[5], data_adc.ch[6],
		data_adc.ch[7], data_adc.ch[8], data_adc.ch[9], data_adc.ch[10], data_adc.ch[11], data_adc.ch[12], data_adc.ch[13],
		data_imu[0].rpy[0], data_imu[0].rpy[1], data_imu[0].rpy[2],
		data_imu[4].rpy[0], data_imu[4].rpy[1], data_imu[4].rpy[2]);
		
//	snprintf(log_msg, MAX_LOG_MSG_LEN, "%.2f %.2f %.2f %.2f %.2f %.2f %.2f %.2f %.2f %.2f %.2f %.2f\r\n",
//		data_imu[0].rpy[0], data_imu[0].rpy[1], data_imu[0].rpy[2],
//		data_imu[1].rpy[0], data_imu[1].rpy[1], data_imu[1].rpy[2],
//		data_imu[2].rpy[0], data_imu[2].rpy[1], data_imu[2].rpy[2],
//		data_imu[3].rpy[0], data_imu[3].rpy[1], data_imu[3].rpy[2]);
//	LogFifo_Push(log_msg);

	uint8_t dim = 0;
	float gyr_sen = 17.5f; 		//500dps sensitivity

	float angle[N_CAN_IMU*2] = {0};
//	angle[0] = data_imu[0].rpy[dim] - data_imu[1].rpy[dim];
//	angle[1] = data_imu[1].rpy[dim] - data_imu[2].rpy[dim];
//	angle[2] = data_imu[2].rpy[dim] - data_imu[3].rpy[dim];
//	angle[3] = data_imu[4].rpy[dim] - data_imu[5].rpy[dim];
//	angle[4] = data_imu[5].rpy[dim] - data_imu[6].rpy[dim];
//	angle[5] = data_imu[6].rpy[dim] - data_imu[7].rpy[dim];

	angle[0] = data_imu[0].rpy[dim];
	angle[1] = data_imu[1].rpy[dim];
	angle[2] = data_imu[2].rpy[dim];
	angle[3] = data_imu[3].rpy[dim];
	angle[4] = data_imu[4].rpy[dim];
	angle[5] = data_imu[5].rpy[dim];
	angle[6] = data_imu[6].rpy[dim];
	angle[7] = data_imu[7].rpy[dim];

	angle[8] = data_imu[0].gyr[dim] * gyr_sen;
	angle[9] = data_imu[1].gyr[dim] * gyr_sen;
	angle[10] = data_imu[2].gyr[dim] * gyr_sen;
	angle[11] = data_imu[3].gyr[dim] * gyr_sen;
	angle[12] = data_imu[4].gyr[dim] * gyr_sen;
	angle[13] = data_imu[5].gyr[dim] * gyr_sen;
	angle[14] = data_imu[6].gyr[dim] * gyr_sen;
	angle[15] = data_imu[7].gyr[dim] * gyr_sen;
	
//	CAN_Tot_TxData_union3_t tx_union3 = {
//		.struc = {
//		    .adc12 = {data_adc[0], data_adc[1], data_adc[2], data_adc[3], data_adc[4], data_adc[5], data_adc[6],
//				data_adc[7], data_adc[8], data_adc[9], data_adc[10], data_adc[11], data_adc[12], data_adc[13]},
//			.imu = {angle[0], angle[1], angle[2], angle[3], angle[4], angle[5]},
//			.reserved = {0}
//		}
//	};
//	CAN_Tot_TxData_union3_t tx_union3 = {.u8 = {0}};
//	memcpy(tx_union3.struc.adc12, data_adc.data, CAN1_ADC_SAMPLE_SIZE);
//	memcpy(tx_union3.struc.imu, angle, sizeof(float) * N_CAN_IMU);

	CAN_Tot_ADC_union_t tx_adc = {.u8 = {0}};
	memcpy(tx_adc.struc.adc12, data_adc.ch, CAN1_ADC_SAMPLE_SIZE);

	CAN_Tot_IMU_union_t tx_imu = {.u8 = {0}};
	memcpy(tx_imu.struc.imu, angle, sizeof(float) * 2 * N_CAN_IMU);

	FDCAN_TxHeaderTypeDef tx_header;
//	  FDCAN_Config_TX(&tx_header, 0x100, FDCAN_DLC_BYTES_64);		
//	  if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, tx_union3.u8) != HAL_OK) {
//		Error_Handler();
//	  }

    FDCAN_Config_TX(&tx_header, 0x100, FDCAN_DLC_BYTES_64);
	if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, tx_adc.u8) != HAL_OK) {
		Error_Handler();
	}
    FDCAN_Config_TX(&tx_header, 0x101, FDCAN_DLC_BYTES_64);
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, tx_imu.u8) != HAL_OK) {
		Error_Handler();
    }
}

//251029 soft-robot (skku+ajou)
void Process_100Hz_3(void)
{
    static skku_data_typedef data_skku;
//	static ajou_flex_data_typedef data_ajou_flex;

	// 1) ADC가 먼저 들어오면 그걸 하나 꺼내 처리하고 종료
    FIFO_Pop(&fifo.can1_skku, &data_skku);
//	FIFO_Pop(&fifo.can2_ajou_flex, &data_ajou_flex);

//	printf("%u %u %u %u %u %u %u %u %u %u %u %u %u\r\n",
//		data_skku.length[0], data_skku.length[1], data_skku.length[2], data_skku.length[3], data_skku.length[4],
//		data_ajou_flex.left[0], data_ajou_flex.left[1], data_ajou_flex.left[2], data_ajou_flex.left[3], 
//		data_ajou_flex.right[0], data_ajou_flex.right[1], data_ajou_flex.right[2], data_ajou_flex.right[3]);

	printf("%u %u %u %u %u\r\n", data_skku.length[0], data_skku.length[1], data_skku.length[2], data_skku.length[3], data_skku.length[4]);

//	printf("%u %u %u %u %u %u %u %u %u %u %u %u\r\n",
//		data_ajou_flex.left[0], data_ajou_flex.left[1], data_ajou_flex.left[2], data_ajou_flex.left[3], 
//		data_ajou_flex.right[0], data_ajou_flex.right[1], data_ajou_flex.right[2], data_ajou_flex.right[3],
//		data_ajou_flex.torque[0], data_ajou_flex.torque[1], data_ajou_flex.torque[2], data_ajou_flex.torque[3]);

//	CAN_Tot_skku_ajou_union_t tx_skku_ajou = {.u8 = {0}};
//	memcpy(tx_skku_ajou.struc.skku, data_skku.length, sizeof(skku_data_typedef));
//	memcpy(tx_skku_ajou.struc.ajou, data_ajou_flex.left, sizeof(ajou_flex_data_typedef));
//
//	FDCAN_TxHeaderTypeDef tx_header;
//    FDCAN_Config_TX(&tx_header, 0x100, FDCAN_DLC_BYTES_64);
//    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, tx_skku_ajou.u8) != HAL_OK) {
//		Error_Handler();
//    }

	memcpy(&esp.spi_tx.struc.skku, &data_skku, CAN1_SKKU_SAMPLE_SIZE);
	esp.flag_stm_tx_ready = 1;
}

//251029 soft-robot (skku+EMG)
void Process_100Hz_4(void)
{
    static skku_data_typedef data_skku;
    static ADC12_Data_t data_adc;
	static uint16_t cmd[4];

	// 1) ADC가 먼저 들어오면 그걸 하나 꺼내 처리하고 종료
    FIFO_Pop(&fifo.can1_skku, &data_skku);
    FIFO_Pop(&fifo.can2_adc12, &data_adc);

	uint16_t th_emg = 200;

	// 1) Lel
	if (data_skku.length[0] > 15000)
	{
		if (data_adc.ch[0] > th_emg)
		{
			cmd[0] = 1;
		}
	} 
	else {
		cmd[0] = 0;
	}
	
	// 2) Lsh
	if (data_skku.length[2] > 15000)
	{
		if (data_adc.ch[1] > th_emg)
		{
			cmd[1] = 2;
		}
	} 
	else {
		cmd[1] = 0;
	}

	// 3) Rel
	if (data_skku.length[1] > 7000)
	{
		if (data_adc.ch[3] > th_emg)
		{
			cmd[2] = 3;
		}
	} 
	else {
		cmd[2] = 0;
	}
	
	// 4) Rsh
	if (data_skku.length[3] > 15000)
	{
		if (data_adc.ch[2] > th_emg)
		{
			cmd[3] = 4;
		}
	} 
	else {
		cmd[3] = 0;
	}

	// 5)
	if (data_skku.length[4] > 14000)
	{
		cmd[4] = 5;
	} 
	else {
		cmd[4] = 0;
	}

//	printf("%u %u %u %u %u %u %u %u %u\r\n", data_skku.length[0], data_skku.length[1], data_skku.length[2], data_skku.length[3], data_skku.length[4],
//			data_adc.ch[0], data_adc.ch[1], data_adc.ch[2], data_adc.ch[3]);

	printf("%u %u %u %u %u %u %u %u %u %u %u %u %u %u\r\n", data_skku.length[0], data_skku.length[1], data_skku.length[2], data_skku.length[3], data_skku.length[4],
			data_adc.ch[0], data_adc.ch[1], data_adc.ch[2], data_adc.ch[3], cmd[0], cmd[1], cmd[2], cmd[3], cmd[4]);

	CAN_Tot_skku_emg_union_t tx_skku_emg = {.u8 = {0}};
	memcpy(tx_skku_emg.struc.skku, data_skku.length, sizeof(skku_data_typedef));
	memcpy(tx_skku_emg.struc.emg, data_adc.ch, sizeof(ADC12_Data_t));
	memcpy(tx_skku_emg.struc.cmd, cmd, sizeof(uint16_t)*5);

	FDCAN_TxHeaderTypeDef tx_header;
    FDCAN_Config_TX(&tx_header, 0x100, FDCAN_DLC_BYTES_64);
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, tx_skku_emg.u8) != HAL_OK) {
		Error_Handler();
    }
}

