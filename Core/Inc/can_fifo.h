#ifndef __CAN_FIFO_H
#define __CAN_FIFO_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

#define SYS_FREQ		100

#define CAN_RXID_ADC 	0x500
#define CAN_RXID_CTRL 	0x401
#define CAN1_RXADD_N	2

#define CAN2_RXID_IMU_START 	0x700

#define FIFO_SIZE 				10 // FIFO�� 100

//bionic
//#define N_CH_ADC				14
//#define CAN1_ADC_SAMPLE_SIZE sizeof(ADC12_Data_t)

//softrobit EMG 4ch
#define N_CH_ADC				4
#define CAN1_ADC_SAMPLE_SIZE sizeof(ADC12_Data_t)

#define N_CAN_IMU				8
#define CAN2_IMU_SAMPLE_SIZE sizeof(IMU_Data_t)

#define N_CAN_SKKU				5
#define CAN1_SKKU_SAMPLE_SIZE sizeof(skku_data_typedef)
#define CAN1_RXID_SKKU_START 	0x100

#define CAN2_AJOU_FLEX_SAMPLE_SIZE sizeof(ajou_flex_data_typedef)
#define CAN2_RXID_AJOU_FLEX_START 	0x001

#define CNT_SYNC 	5
#define CNT_AVG 	1

#define CTRL_CH		2

//--------------------------------------------------------------------------------------------
typedef struct {
    uint16_t ch[N_CH_ADC];
} ADC12_Data_t;

typedef struct {
    int16_t acc[3];
    int16_t gyr[3];
    float rpy[3];
} IMU_Data_t;

typedef struct {
	uint16_t length[N_CAN_SKKU];
} skku_data_typedef;

typedef struct {
	uint16_t left[4];
	uint16_t right[4];
	uint16_t torque[4];
} ajou_flex_data_typedef;

typedef struct {
    void* buffer;
    uint32_t sample_size;
    uint32_t max_samples;
    uint32_t head;
    uint32_t tail;
    uint32_t count;
} FIFO_t;

typedef struct {
	FIFO_t can1_skku;		// CAN1 (0x100-0x104)
    FIFO_t can2_ajou_flex;  // CAN2 (0x001-0x003)
    FIFO_t can2_adc12;      // CAN1 (0x600)
    FIFO_t can2_imu[N_CAN_IMU];  // CAN2 (0x700-0x703) or (0x710-0x717)
} CAN_FIFO_Manager_t;

//--------------------------------------------------------------------------------------------
//#pragma pack(push, 1)
typedef struct {
    uint16_t 	adc12[4];		//8
    int16_t 	imu1_acc[3];	//6
    int16_t 	imu1_gyr[3];	//6
    float 		imu1_rpy[3];	//12
    int16_t 	imu2_acc[3];	//6
    int16_t 	imu2_gyr[3];	//6
    float 		imu2_rpy[3];	//12
	float		th_imu;			//4
    uint16_t 	th_adc12;		//2
	uint16_t 	state_temp;		//1
//	uint8_t 	state_fan;		//1
} CAN_Tot_TxData_t;				//64
//#pragma pack(pop)

typedef union {
	CAN_Tot_TxData_t struc;
	uint8_t u8[64];
} CAN_Tot_TxData_union_t;

//#pragma pack(push, 1)
typedef struct {
    uint16_t 	adc12[4];		//8
    float 		imu1_rpy[3];	//12
    float 		imu2_rpy[3];	//12
   	float		ctrl_temp[2];	//8
	float		mon_temp[2];	//8
	float		th_imu1;		//4
	float		th_imu2;		//4
    uint16_t 	th_adc12;		//2
	uint8_t 	mon_pwm[2];		//2
	uint8_t 	mon_fan[2];		//2
	uint8_t		reserved[2];	//2
} CAN_Tot_TxData2_t;			//64
//#pragma pack(pop)

typedef union {
	CAN_Tot_TxData2_t struc;
	uint8_t u8[64];
} CAN_Tot_TxData_union2_t;

#define RESERVE_BYTE3	(64 - N_CH_ADC*2 - N_CAN_IMU*4)
typedef struct {
    uint16_t 	adc12[N_CH_ADC];			//28
    float 		imu[N_CAN_IMU];				//32
	uint8_t		reserved[RESERVE_BYTE3];	//4
} CAN_Tot_TxData3_t;						//64

typedef union {
	CAN_Tot_TxData3_t struc;
	uint8_t u8[64];
} CAN_Tot_TxData_union3_t;

//--------------------------------------------------------------------------------------------
#define RESERVE_BYTE_ADC	(64 - N_CH_ADC*2)
typedef struct {
    uint16_t 	adc12[N_CH_ADC];			//28
	uint8_t		reserved[RESERVE_BYTE_ADC];		//36
} CAN_Tot_ADC_t;							//64

typedef union {
	CAN_Tot_ADC_t struc;
	uint8_t u8[64];
} CAN_Tot_ADC_union_t;

//--------------------------------------------------------------------------------------------
#define RESERVE_BYTE_IMU	(64 - N_CAN_IMU*2*4)
typedef struct {
    float 		imu[N_CAN_IMU*2];
//	uint8_t		reserved[RESERVE_BYTE_IMU];
} CAN_Tot_IMU_t;							//64

typedef union {
	CAN_Tot_IMU_t struc;
	uint8_t u8[64];
} CAN_Tot_IMU_union_t;

//--------------------------------------------------------------------------------------------
#define RESERVE_BYTE_SKKU_AJOU	(64 - N_CAN_SKKU*2 - 12*2)
typedef struct {
    uint16_t 		skku[N_CAN_SKKU];
	uint16_t 		ajou[12];
	uint8_t		reserved[RESERVE_BYTE_SKKU_AJOU];
} CAN_Tot_skku_ajou_t;							//64

typedef union {
	CAN_Tot_skku_ajou_t struc;
	uint8_t u8[64];
} CAN_Tot_skku_ajou_union_t;

//--------------------------------------------------------------------------------------------
#define RESERVE_BYTE_SKKU_EMG	(64 - N_CAN_SKKU*2 - N_CH_ADC*2 - 5*2)
typedef struct {
    uint16_t 		skku[N_CAN_SKKU];
	uint16_t 		emg[N_CH_ADC];
	uint16_t		cmd[5];
	uint8_t		reserved[RESERVE_BYTE_SKKU_EMG];
} CAN_Tot_skku_emg_t;							//64

typedef union {
	CAN_Tot_skku_emg_t struc;
	uint8_t u8[64];
} CAN_Tot_skku_emg_union_t;

//--------------------------------------------------------------------------------------------
#define TX_BYTE_FDCAN				64
#define TX_BYTE_DATA				(CTRL_CH*5)
#define TX_BYTE_RESERVED			(TX_BYTE_FDCAN-TX_BYTE_DATA)

typedef struct {
	uint8_t pwm[CTRL_CH];
	uint8_t fan[CTRL_CH];
	uint8_t pid_enable[CTRL_CH];
	uint16_t target_temp[CTRL_CH];
	uint8_t reserved[TX_BYTE_RESERVED];
}Buf_FDCAN_Tx_typedef;

typedef union {
	uint8_t u8[TX_BYTE_FDCAN];
	Buf_FDCAN_Tx_typedef struc;
}Buf_FDCAN_Tx_Union_typedef;

#define RX_BYTE_FDCAN				24
#define RX_BYTE_DATA				(CTRL_CH*4)
#define RX_BYTE_RESERVED			(RX_BYTE_FDCAN-RX_BYTE_DATA)

typedef struct {
	uint8_t pwm[CTRL_CH];
	uint8_t fan[CTRL_CH];
	uint16_t temp[CTRL_CH];
	uint8_t reserved[RX_BYTE_RESERVED];
}Buf_FDCAN_Rx_typedef;

//typedef union {
//	uint8_t uint8[RX_BYTE_FDCAN];
//	Buf_FDCAN_Rx_typedef struc;
//}Buf_FDCAN_Rx_Union_typedef;

//--------------------------------------------------------------------------------------------
extern CAN_FIFO_Manager_t fifo;

//--------------------------------------------------------------------------------------------
void FIFO_Push(FIFO_t* fifo, void* data);
bool FIFO_Pop(FIFO_t* fifo, void* data);
bool FIFO_Pop_Multiple(FIFO_t* fifo, void* data_array, uint32_t num_samples);
bool FIFO_IsFull(FIFO_t* fifo);
bool FIFO_IsEmpty(FIFO_t* fifo);
void FIFO_Init(FIFO_t* fifo);

float temp_uint_to_float(uint16_t adc_val);
uint16_t temp_float_to_uint(float temp_c);

void Process_100Hz(void);
void Process_100Hz_1(void);
void Process_100Hz_2(void);
void Process_100Hz_3(void);
void Process_100Hz_4(void);

#ifdef __cplusplus
}
#endif

#endif /* __CAN_FIFO_H */
