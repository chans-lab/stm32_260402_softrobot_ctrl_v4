#ifndef __COMM_PROTOCOL_H
#define __COMM_PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "common_defs.h"
#include "sensors.h"   /* LSM6DSV16X_Can_Data_t, SENSOR_IMU_CH */

/* ── 설정 ── */
#define COMM_CMD_BUFFER_SIZE      128U
#define TELEM_HEADER_BYTE1        0xAAU
#define TELEM_HEADER_BYTE2        0x55U
#define TELEM_PERIOD_DEFAULT_MS   10U    /* 기본 전송 주기 (100Hz) */

/*
 * ── 텔레메트리 모드 ──
 *   TELEM_OFF    : 전송 안 함
 *   TELEM_FULL   : 전체 프레임 238 bytes (UART: header[2]+payload+crc16 / SPI: ESP_SPI_TxFrame_t 래퍼)
 *   TELEM_PRESET : 필드 마스크로 선택된 필드만
 */
typedef enum {
    TELEM_OFF    = 0,
    TELEM_FULL   = 1,
    TELEM_PRESET = 2,
} TelemMode_t;

/*
 * ── 프리셋 필드 마스크 ──
 *   각 비트가 특정 필드 그룹을 활성화
 */
#define TELEM_FIELD_ACTUATOR  (1U << 0)  /* 온도+PWM+모드+fault  6×11=66B */
#define TELEM_FIELD_FORCE     (1U << 1)  /* force+biotorque 4ch  8+8=16B  */
#define TELEM_FIELD_BIO       (1U << 2)  /* 생체센서 5ch         5×2=10B  */
#define TELEM_FIELD_FAN       (1U << 3)  /* 팬 듀티 6ch          6B       */
#define TELEM_FIELD_DISP      (1U << 4)  /* 변위센서×5           10B      */
#define TELEM_FIELD_IMU       (1U << 5)  /* IMU×5               120B     */
#define TELEM_FIELD_STATUS    (1U << 6)  /* can_valid+system     2B       */

/* 기본 프리셋: ACTUATOR + FORCE + DISP + FAN + STATUS (~102B) */
#define TELEM_PRESET_DEFAULT  (TELEM_FIELD_ACTUATOR | TELEM_FIELD_FORCE | \
                               TELEM_FIELD_DISP     | TELEM_FIELD_FAN   | \
                               TELEM_FIELD_STATUS)

/*
 * ── 텔레메트리 페이로드 (TelemetryLoad_t, 234 bytes, packed) ──
 *
 * [Timestamp]   4B   timestamp_ms
 * [Actuator]   66B   6ch × 11B
 * [Force]       8B   force[4]  uint16
 * [Biotorque]   8B   biotorque[4] uint16
 * [Bio]        10B   bio[5]    int16
 * [Disp]       10B   displacement[5] uint16 (CAN2 0x100~0x104)
 * [IMU×5]     120B   5×24B (CAN2 0x700~0x704)
 * [Fan]         6B   fan_duty[6]
 * [Status]      2B   can_valid + system_state
 * Total:      234B
 */
#define TELEM_LOAD_SIZE   234U   /* TelemetryLoad_t — SPI 페이로드 / UART 내부 데이터 */
#define TELEM_FRAME_SIZE  238U   /* TelemetryFrame_t — UART 전체 프레임 (header[2]+load+crc16) */

/* 채널별 구동기 상태 (11 bytes) */
typedef struct __attribute__((packed)) {
    float   current_temp;
    float   target_value;
    uint8_t pwm_duty;
    uint8_t control_mode;
    uint8_t fault_flag;    /* bit0=overtemp, bit1=sensor_fault */
} ActuatorStatus_t;

/* 텔레메트리 순수 데이터 페이로드 (234B) — SPI용 및 UART TelemetryFrame_t 내부 */
typedef struct __attribute__((packed)) {
    uint32_t              timestamp_ms;
    ActuatorStatus_t      actuator[CTRL_CH];
    uint16_t              force[4];
    uint16_t              biotorque[4];
    int16_t               bio[5];
    uint16_t              displacement[SENSOR_DISP_CH];
    LSM6DSV16X_Can_Data_t imu[SENSOR_IMU_CH];
    uint8_t               fan_duty[CTRL_CH];
    uint8_t               can_valid;
    uint8_t               system_state;
} TelemetryLoad_t;

/* FULL 텔레메트리 프레임 (UART용, 238B) — header[2] + payload + crc16 */
typedef struct __attribute__((packed)) {
    uint8_t         header[2];
    TelemetryLoad_t load;
    uint16_t        crc16;
} TelemetryFrame_t;

/*
 * ── PRESET 프레임 포맷 (가변 길이) ──
 *
 * [0xAA][0x55][MASK_LO][MASK_HI][timestamp(4B)][...선택 필드...][CRC_LO][CRC_HI]
 *
 * 필드 순서 (mask에 포함된 것만, 순서 고정):
 *   ACTUATOR → FORCE+BIOTORQUE → BIO → FAN → IMU → STATUS
 */
#define TELEM_PRESET_HDR_SIZE   8U   /* 0xAA 0x55 MASK(2) timestamp(4) */

/* ── 명령 ID ── */
typedef enum {
    CMD_MODE = 0,
    CMD_PWM,
    CMD_PID,
    CMD_STOP,
    CMD_FAN,
    CMD_RESET,
    CMD_STATUS,
    CMD_TELEM,    /* TELEM START FULL/PRESET [ms] | TELEM STOP | TELEM FIELD <name> <0|1> */
    CMD_UNKNOWN
} CommandID_t;

/* 파싱 결과 */
typedef struct {
    CommandID_t cmd_id;
    uint8_t     channel;
    float       param1;
    float       param2;
    float       param3;
    char        str1[16];
    char        str2[16];
    uint8_t     valid;
} ParsedCommand_t;

/* ── API ── */
void     Comm_Init(void);
void     Comm_Tick(void);              /* main loop에서 호출 — 주기 도달 시 자동 전송 */
int32_t  Comm_SendTelemetry(void);     /* 즉시 전송 (STATUS 명령 등) */
void     Comm_ProcessCommands(void);
void     Comm_RxByteCallback(uint8_t data);
int32_t  Comm_ParseCommand(const char *cmd_str, ParsedCommand_t *result);
int32_t  Comm_ExecuteCommand(const ParsedCommand_t *cmd);
uint16_t Comm_CalculateCRC16(const uint8_t *data, uint16_t length);
void     Comm_BuildFullFrame(TelemetryLoad_t *f);   /* esp_comm.c 및 send_full에서 호출 */

/* 텔레메트리 상태 조회 */
TelemMode_t Comm_GetTelemMode(void);
uint16_t    Comm_GetTelemFieldMask(void);

#ifdef __cplusplus
}
#endif

#endif /* __COMM_PROTOCOL_H */
