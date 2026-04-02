#ifndef __COMMON_DEFS_H
#define __COMMON_DEFS_H

#include <stdint.h>

/* ── NVIC 우선순위 (모든 우선순위는 여기서만 정의) ── */
#define NVIC_PRIO_FDCAN       3U
#define NVIC_PRIO_UART3_RX    4U
#define NVIC_PRIO_TIM8        5U
#define NVIC_PRIO_ADC_DMA     6U
#define NVIC_PRIO_I2C4        7U
#define NVIC_PRIO_EXTI_ESP    8U   /* ESP_GPIO0(EXTI2) + ESP_GPIO1(EXTI15_10) */
/* SysTick = 15 (HAL 기본값, 변경 금지) */

/* ── SMA 채널 ── */            // 힘센서 부착 위치 고려 구동기 말단 부착위치 기준으로 명명, 전완 => 팔꿈치 / 이두 => 어깨 로 이해하면 됨.
#define CTRL_CH               6U
#define CH_FOREARM_L          0U
#define CH_FOREARM_R          1U
#define CH_BICEPS_L           2U
#define CH_BICEPS_R           3U
#define CH_WAIST_L            4U
#define CH_WAIST_R            5U

/* ── 채널별 활성화 (미부착 채널은 0으로 설정) ── */
#define CH0_ENABLE            1U   /* CH_FOREARM_L */
#define CH1_ENABLE            1U   /* CH_FOREARM_R */
#define CH2_ENABLE            1U   /* CH_BICEPS_L  */
#define CH3_ENABLE            1U   /* CH_BICEPS_R  */
#define CH4_ENABLE            1U   /* CH_WAIST_L   */
#define CH5_ENABLE            1U   /* CH_WAIST_R   */

/*
 * ── 추후 추가 기능 (0 = 미구현, 1 = 활성화) ──
 *   ROBOT_CTRL   : 통합 로봇 제어 알고리즘 — 개별 구동기 위의 상위 제어기
 *   INTENT_RECOG : 의도인식 알고리즘 — IMU/변위/힘 기반 착용자 의도 ON/OFF 출력
 *   ESP_COMM     : ESP 무선통신 슬레이브 — USART2(AT) + SPI1(데이터)
 */
#define FEATURE_ROBOT_CTRL    0U
#define FEATURE_INTENT_RECOG  0U
#define FEATURE_ESP_COMM      1U
/* 1U: 핸드셰이크 무시하고 항상 전송 (배선 디버깅용, 실사용 시 0U로 변경) */
#define ESP_COMM_BYPASS_HANDSHAKE  1U

/* ── CAN ID ── */
/* CAN1: 웨어러블 힘/바이오 통합 MCU (64바이트 FD 프레임, 단일 ID) */
#define CAN1_ID_WEARABLE      0x001U
/* CAN2: 변위센서 (2B Little-Endian, 0x100~0x104) */
#define CAN2_ID_DISP_START    0x100U
#define CAN2_ID_DISP_END      0x104U
/* CAN2: IMU LSM6DSV16X (24B, acc/gyr LE int16 + rpy float, ID 미확정 0x700~0x704) */
#define CAN2_ID_IMU_START     0x700U
#define CAN2_ID_IMU_END       0x704U

/* ── GPIO 매크로 ── */
/* GPIO: PORT/PIN은 컴파일 타임 상수만 사용. BSRR atomic 쓰기 (RMW 불필요) */
#define GPIO_WRITE_0(PORT, PIN)  (((PORT)->BSRR = ((uint32_t)(PIN) << 16U)))
#define GPIO_WRITE_1(PORT, PIN)  (((PORT)->BSRR = (PIN)))
#define GPIO_TOGGLE(PORT, PIN)   (((PORT)->BSRR = (((((PORT)->ODR) & (PIN)) << 16U) | (~((PORT)->ODR) & (PIN)))))

/* LED: active LOW (핀 LOW = LED ON) */
#define LED1_ON      GPIO_WRITE_0(LED1_GPIO_Port, LED1_Pin)
#define LED1_OFF     GPIO_WRITE_1(LED1_GPIO_Port, LED1_Pin)
#define LED1_TOGGLE  GPIO_TOGGLE(LED1_GPIO_Port, LED1_Pin)
#define LED2_ON      GPIO_WRITE_0(LED2_GPIO_Port, LED2_Pin)
#define LED2_OFF     GPIO_WRITE_1(LED2_GPIO_Port, LED2_Pin)
#define LED2_TOGGLE  GPIO_TOGGLE(LED2_GPIO_Port, LED2_Pin)

/* ── 제어 모드 ── */
typedef enum {
    SMA_MODE_DISABLED     = 0,
    SMA_MODE_OPEN_LOOP    = 1,
    SMA_MODE_TEMP_CONTROL = 2,
    SMA_MODE_FORCE_CONTROL = 3,
} SMA_Mode_t;

/* ── 공통 에러 코드 ── */
typedef enum {
    APP_OK    = 0,
    APP_ERROR = 1,
    APP_BUSY  = 2,
} App_Status_t;

#endif /* __COMMON_DEFS_H */
