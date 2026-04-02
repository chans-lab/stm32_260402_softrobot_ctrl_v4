#ifndef __SENSORS_H
#define __SENSORS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "fdcan.h"        /* BSP_CAN_Frame_t */
#include "common_defs.h"  /* CAN1_ID_WEARABLE, CAN2_ID_IMU_DISP */

/* ── 채널 수 ── */
#define SENSOR_TEMP_CH    6U   /* 온도 — ADC (SMA 채널과 1:1) */
#define SENSOR_IMU_CH     5U   /* IMU — CAN2 (TBD) */
#define SENSOR_DISP_CH    5U   /* 변위센서 — CAN2 (TBD) */

/* CAN1_ID_WEARABLE, CAN2_ID_IMU_DISP → common_defs.h 참조 */

/* ── valid_flag 비트 ── */
#define CAN_VALID_WEARABLE (1U << 0)   /* CAN1 웨어러블 패킷 수신됨 */
#define CAN_VALID_IMU      (1U << 1)   /* CAN2 IMU (TBD) */
#define CAN_VALID_DISP     (1U << 2)   /* CAN2 변위 (TBD) */

/* ── 온도 한계값 ── */
#define TEMP_MIN_VALID          -10.0f
#define TEMP_MAX_VALID          400.0f   /* K타입 열전대 */
#define TEMP_FILTER_SIZE        4U
#define TEMP_OUTLIER_THRESHOLD  10.0f

/*
 * CAN1 웨어러블 패킷 레이아웃 (64 bytes, Big-Endian)
 * Value = Data[n]*256 + Data[n+1]
 *
 * [웨어러블 힘센서]
 *  0~ 1  Biotorque_forearm_left   uint16
 *  2~ 3  Force_forearm_left       uint16
 *  4~ 5  Biotorque_bicep_left     uint16
 *  6~ 7  Force_bicep_left         uint16
 *  8~ 9  Biotorque_forearm_right  uint16
 * 10~11  Force_forearm_right      uint16
 * 12~13  Biotorque_bicep_right    uint16
 * 14~15  Force_bicep_right        uint16
 * 16~17  Cinput_forearm_left      uint16  (raw, Zeroset X)
 * 18~19  Cinput_bicep_left        uint16
 * 20~21  Cinput_forearm_right     uint16
 * 22~23  Cinput_bicep_right       uint16
 *
 * [유연 생체 센서]
 * 24~25  Bio_arm_left             int16
 * 26~27  Bio_shoulder_left        int16
 * 28~29  Bio_waist                int16
 * 30~31  Bio_arm_right            int16
 * 32~33  Bio_shoulder_right       int16
 * 34~57  Cinput_Fabric[0~11]      uint16 ×12
 * 58~63  Reserved
 */

/* 힘/바이오토크 채널 인덱스 (SMA 채널 CH0~CH3과 매핑) */
typedef enum {
    SENS_FOREARM_L = 0,   /* CH_FOREARM_L */
    SENS_BICEPS_L  = 1,   /* CH_BICEPS_L  */
    SENS_FOREARM_R = 2,   /* CH_FOREARM_R */
    SENS_BICEPS_R  = 3,   /* CH_BICEPS_R  */
    SENS_FORCE_CH  = 4,
} SensorForceIdx_t;

/* CAN1 웨어러블 데이터 */
typedef struct {
    uint16_t biotorque[SENS_FORCE_CH];   /* FL, BL, FR, BR */
    uint16_t force[SENS_FORCE_CH];       /* FL, BL, FR, BR */
    uint16_t cinput[SENS_FORCE_CH];      /* FL, BL, FR, BR raw */
    int16_t  bio_arm_left;
    int16_t  bio_shoulder_left;
    int16_t  bio_waist;
    int16_t  bio_arm_right;
    int16_t  bio_shoulder_right;
    uint16_t cinput_fabric[12];
} WearableSensorData_t;

/* IMU 데이터 — LSM6DSV16X, 24 bytes */
typedef struct {
    int16_t acc[3];
    int16_t gyr[3];
    float   rpy[3];
} LSM6DSV16X_Can_Data_t;

/* CAN 통합 */
typedef struct {
    WearableSensorData_t  wearable;                 /* CAN1 */
    LSM6DSV16X_Can_Data_t imu[SENSOR_IMU_CH];       /* CAN2 — TBD */
    uint16_t              displacement[SENSOR_DISP_CH]; /* CAN2 — TBD */
    uint32_t              timestamp;
    uint8_t               valid_flag;
} CANSensorData_t;

/* ADC 온도 (AD8495 + K타입 열전대) */
typedef struct {
    uint16_t raw[SENSOR_TEMP_CH];
    float    temp_c[SENSOR_TEMP_CH];
    uint8_t  sensor_fault[SENSOR_TEMP_CH];
    uint32_t timestamp;
    uint32_t update_count;
} ADCSensorData_t;

/* 통합 센서 데이터 */
typedef struct {
    CANSensorData_t can;
    ADCSensorData_t adc;
} SensorData_t;

/* ── API ── */
void                Sensor_Init(void);
int32_t             Sensor_UpdateCAN(const BSP_CAN_Frame_t *frame);
void                Sensor_UpdateADC(const uint16_t *buf);
const SensorData_t *Sensor_GetData(void);
int32_t             Sensor_GetTemperature(uint8_t ch, float *temp_c);
int32_t             Sensor_GetForce(SensorForceIdx_t ch, uint16_t *force);
uint8_t             Sensor_IsCANDataValid(void);
uint8_t             Sensor_IsTempSensorFault(uint8_t ch);
uint8_t             Sensor_CheckTimeout(uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* __SENSORS_H */
