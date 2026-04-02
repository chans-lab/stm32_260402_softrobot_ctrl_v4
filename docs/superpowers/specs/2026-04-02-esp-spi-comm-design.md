# ESP SPI Communication Design

**Date:** 2026-04-02  
**Status:** Approved

## Overview

STM32H725 (v3.1 보드)에서 ESP32 슬레이브로 센서/구동기 텔레메트리를 SPI1을 통해 전송하는 기능 구현.  
레거시 코드(`legacy_core`)의 SPI 통신 방식을 기반으로, 현재 v4의 텔레메트리 데이터 구조에 맞게 적용.

---

## Hardware

| 핀 | MCU 포트 | 방향 | 역할 |
|----|---------|------|------|
| ESP_SCK | PA5 | OUT | SPI1 SCK |
| ESP_MISO | PA6 | IN | SPI1 MISO |
| ESP_MOSI | PA7 | OUT | SPI1 MOSI |
| ESP_CS | PC4 | OUT (GPIO) | Chip Select (active LOW, SW 제어) |
| ESP_GPIO0 | PB2 | IN (EXTI) | `spi_rx_ready` — HIGH=ESP 수신 준비됨 |
| ESP_GPIO1 | PB10 | IN (EXTI) | `wifi_conn` — HIGH=WiFi 연결됨 |

SPI1 설정 (기존 `MX_SPI1_Init()` 그대로 사용):
- MASTER, 2Lines, 8bit, CPOL=LOW, CPHA=1EDGE, NSS_SOFT, Prescaler=16, MSB first

---

## Frame Format

### TelemetryFrame_t 수정 (`comm_protocol.h`)

UART 전용이었던 `header[2]`와 `crc16` 필드를 주석 처리하여 SPI 페이로드로 사용 가능하게 변경.

```c
typedef struct __attribute__((packed)) {
    // uint8_t  header[2];       /* UART 전용 — SPI 사용 시 ESP_SPI_TxFrame_t의 header로 대체 */
    uint32_t              timestamp_ms;
    ActuatorStatus_t      actuator[CTRL_CH];   /* 66B */
    uint16_t              force[4];             /* 8B  */
    uint16_t              biotorque[4];         /* 8B  */
    int16_t               bio[5];               /* 10B */
    uint16_t              displacement[SENSOR_DISP_CH]; /* 10B */
    LSM6DSV16X_Can_Data_t imu[SENSOR_IMU_CH];   /* 120B */
    uint8_t               fan_duty[CTRL_CH];    /* 6B  */
    uint8_t               can_valid;
    uint8_t               system_state;
    // uint16_t crc16;           /* UART 전용 — SPI 사용 시 ESP_SPI_TxFrame_t의 crc_xor으로 대체 */
} TelemetryFrame_t;
```

수정 후 크기: 238 - 2(header) - 2(crc16) = **234B**

### ESP_SPI_TxFrame_t (`esp_comm.h`)

```c
typedef struct __attribute__((packed)) {
    uint8_t          header[4];   /* {0xAA, 0x55, 0x00, 0x00} — UART header와 동일한 magic byte 사용 */
    TelemetryFrame_t data;        /* 234B */
    uint8_t          crc_xor;     /* XOR CRC — header 포함 전체 payload에 대해 계산 */
} ESP_SPI_TxFrame_t;
/* 총 크기: 4 + 234 + 1 = 239B */
```

---

## Module: esp_comm

### 파일
- `Core/Inc/esp_comm.h`
- `Core/Src/esp_comm.c`

### 내부 상태

```c
static volatile uint8_t s_spi_rx_ready = 0;  /* EXTI: ESP_GPIO0 */
static volatile uint8_t s_wifi_conn    = 0;  /* EXTI: ESP_GPIO1 */
static ESP_SPI_TxFrame_t s_tx_frame;
static uint8_t           s_rx_buf[sizeof(ESP_SPI_TxFrame_t)];
```

### Public API

```c
void ESP_Comm_Init(void);
void ESP_Comm_Tick(void);                      /* main loop에서 호출 */
void ESP_Comm_GPIO0_Callback(uint8_t state);  /* EXTI rising/falling → stm32h7xx_it.c에서 호출 */
void ESP_Comm_GPIO1_Callback(uint8_t state);
```

### 전송 조건 (레거시 동일)

```
s_wifi_conn == 0 && s_spi_rx_ready == 1
```

### 전송 흐름

```
ESP_Comm_Tick()
  1. 조건 체크 (wifi_conn==0 && spi_rx_ready==1)
  2. TelemetryFrame_t 필드 채움 (Sensor_GetData() + SMA_GetChannelState())
  3. XOR CRC 계산 (header + data 전체)
  4. ESP_CS_Enable()   → PC4 LOW
  5. HAL_SPI_TransmitReceive(&hspi1, tx_buf, rx_buf, sizeof(ESP_SPI_TxFrame_t), 10ms timeout)
  6. ESP_CS_Disable()  → PC4 HIGH
```

### XOR CRC

레거시와 동일:
```c
uint8_t xor_crc(const uint8_t *data, size_t len);
/* 초기값 0x00, 전체 바이트 XOR */
```

---

## main.c / stm32h7xx_it.c 변경

### main.c

```c
/* FEATURE_ESP_COMM 활성화 */
#define FEATURE_ESP_COMM  1U   /* common_defs.h */

/* USER CODE BEGIN 2 */
#if FEATURE_ESP_COMM
    ESP_Comm_Init();
#endif

/* main loop */
#if FEATURE_ESP_COMM
    ESP_Comm_Tick();
#endif
```

### stm32h7xx_it.c — EXTI 핸들러

`EXTI2_IRQHandler` (ESP_GPIO0, PB2) 및 `EXTI15_10_IRQHandler` (ESP_GPIO1, PB10)에 콜백 추가:

```c
ESP_Comm_GPIO0_Callback(HAL_GPIO_ReadPin(ESP_GPIO0_GPIO_Port, ESP_GPIO0_Pin));
ESP_Comm_GPIO1_Callback(HAL_GPIO_ReadPin(ESP_GPIO1_GPIO_Port, ESP_GPIO1_Pin));
```

NVIC 우선순위는 `common_defs.h`에 추가 (SPI1 전송이 I2C4보다 낮아야 함 → prio 8 제안).

---

## 범위 외 (추후)

- ESP→STM 역방향 명령 파싱 (`s_rx_buf` 활용)
- DMA 방식으로 교체
- UART 텔레메트리 복구 (header/crc16 재활성화 또는 별도 UART 전용 struct 분리)
