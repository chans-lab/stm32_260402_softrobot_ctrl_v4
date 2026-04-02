/**
 * esp32_spi_slave.ino
 * STM32H725 텔레메트리 SPI 수신 슬레이브 — XIAO ESP32-C6
 *
 * 프레임: header[4](0xAA 0x55 0x00 0x00) + TelemetryLoad_t(234B) + crc_xor(1B) = 239B
 * SPI:    Mode 0 (CPOL=0, CPHA=0), 8bit, MSB first, CS active-LOW
 * 핸드셰이크:
 *   PIN_SPI_RDY → STM32 PB2 (ESP_GPIO0)  : HIGH = 수신 준비
 *   PIN_WIFI    → STM32 PB10 (ESP_GPIO1) : LOW  = "WiFi 연결됨" (STM32 전송 조건)
 *
 * ─── 배선 ───────────────────────────────────────────────────────
 *  STM32 핀   | XIAO ESP32-C6 핀
 *  PA5 (SCK)  | D8  (GPIO19)
 *  PA6 (MISO) | D9  (GPIO20)   ← MISO는 현재 미사용(더미)
 *  PA7 (MOSI) | D10 (GPIO18)
 *  PC4 (CS)   | D3  (GPIO21)   ← active LOW
 *  PB2 (GPIO0)| D0  (GPIO0)    ← output: HIGH=ready
 *  PB10(GPIO1)| D1  (GPIO1)    ← output: LOW=wifi ok
 * ────────────────────────────────────────────────────────────────
 *
 * 주의: XIAO ESP32-C6 핀 번호는 보드 버전마다 다를 수 있음.
 *       실제 배선 후 핀 정의를 확인하고 조정할 것.
 */

#include <Arduino.h>
#include "driver/spi_slave.h"
#include "driver/gpio.h"
#include "esp_heap_caps.h"

// ── 핀 정의 ──────────────────────────────────────────────────────────────
#define SPI_HOST_DEV    SPI2_HOST
#define PIN_SCK         GPIO_NUM_19   // D8  ← STM32 PA5
#define PIN_MISO        GPIO_NUM_20   // D9  → STM32 PA6 (더미)
#define PIN_MOSI        GPIO_NUM_18   // D10 ← STM32 PA7
#define PIN_CS          GPIO_NUM_21   // D3  ← STM32 PC4 (active LOW)
#define PIN_SPI_RDY     GPIO_NUM_0    // D0  → STM32 PB2 (HIGH=수신준비)
#define PIN_WIFI        GPIO_NUM_1    // D1  → STM32 PB10 (LOW="WiFi연결됨")

// ── 프레임 상수 ──────────────────────────────────────────────────────────
#define FRAME_SIZE      239

// 버퍼 내 필드 오프셋 (header 4B 포함)
#define OFF_TIMESTAMP   4    // uint32_t
#define OFF_ACTUATOR    8    // ActuatorStatus_t[6] = 66B
#define OFF_FORCE       74   // uint16_t[4] = 8B
#define OFF_BIOTORQUE   82   // uint16_t[4] = 8B
#define OFF_BIO         90   // int16_t[5] = 10B
#define OFF_DISP        100  // uint16_t[5] = 10B
#define OFF_IMU         110  // LSM6DSV16X[5] = 120B
#define OFF_FAN         230  // uint8_t[6] = 6B
#define OFF_CAN_VALID   236  // uint8_t
#define OFF_SYS_STATE   237  // uint8_t
#define OFF_CRC         238  // uint8_t (마지막 바이트)

// ── 수신 버퍼 (DMA 캐퍼블 힙) ─────────────────────────────────────────────
static uint8_t *s_rx_buf = nullptr;
static uint8_t  s_tx_buf[FRAME_SIZE];  // MISO 더미

// ── 통계 ─────────────────────────────────────────────────────────────────
static uint32_t s_ok  = 0;
static uint32_t s_err = 0;

// ─────────────────────────────────────────────────────────────────────────
// XOR CRC 계산 (STM32 esp_xor_crc와 동일)
// ─────────────────────────────────────────────────────────────────────────
static uint8_t calc_xor_crc(const uint8_t *data, uint16_t len)
{
    uint8_t crc = 0x00;
    for (uint16_t i = 0; i < len; i++) crc ^= data[i];
    return crc;
}

// ─────────────────────────────────────────────────────────────────────────
// 프레임 검증: 헤더 + XOR CRC
// ─────────────────────────────────────────────────────────────────────────
static bool verify_frame(const uint8_t *buf)
{
    if (buf[0] != 0xAA || buf[1] != 0x55) return false;
    uint8_t expected_crc = calc_xor_crc(buf, FRAME_SIZE - 1);
    return (expected_crc == buf[OFF_CRC]);
}

// ─────────────────────────────────────────────────────────────────────────
// 텔레메트리 시리얼 출력 (주요 필드만)
// ─────────────────────────────────────────────────────────────────────────
static void print_telemetry(const uint8_t *buf)
{
    uint32_t ts;
    memcpy(&ts, buf + OFF_TIMESTAMP, 4);

    uint16_t force[4];
    memcpy(force, buf + OFF_FORCE, 8);

    uint16_t disp[5];
    memcpy(disp, buf + OFF_DISP, 10);

    uint8_t fan[6];
    memcpy(fan, buf + OFF_FAN, 6);

    uint8_t can_valid   = buf[OFF_CAN_VALID];
    uint8_t sys_state   = buf[OFF_SYS_STATE];

    Serial.printf(
        "[%lu] TS=%lums | "
        "F[N]=%u %u %u %u | "
        "D[mm]=%u %u %u %u %u | "
        "Fan=%u %u %u %u %u %u | "
        "CAN=%u SYS=%u | OK=%lu ERR=%lu\n",
        (unsigned long)(s_ok + s_err),
        (unsigned long)ts,
        force[0], force[1], force[2], force[3],
        disp[0],  disp[1],  disp[2],  disp[3],  disp[4],
        fan[0],   fan[1],   fan[2],   fan[3],   fan[4],  fan[5],
        can_valid, sys_state,
        (unsigned long)s_ok,
        (unsigned long)s_err
    );
}

// ─────────────────────────────────────────────────────────────────────────
// 핸드셰이크: 수신 준비 신호
// ─────────────────────────────────────────────────────────────────────────
static inline void set_spi_ready(bool ready)
{
    gpio_set_level(PIN_SPI_RDY, ready ? 1 : 0);
}

// ─────────────────────────────────────────────────────────────────────────
// setup
// ─────────────────────────────────────────────────────────────────────────
void setup()
{
    Serial.begin(115200);
    delay(500);
    Serial.println("=== STM32→ESP32-C6 SPI Slave (XIAO) ===");
    Serial.printf("Frame size: %d bytes\n", FRAME_SIZE);

    // 핸드셰이크 GPIO 초기화
    gpio_config_t io = {};
    io.mode         = GPIO_MODE_OUTPUT;
    io.pin_bit_mask = (1ULL << PIN_SPI_RDY) | (1ULL << PIN_WIFI);
    io.intr_type    = GPIO_INTR_DISABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.pull_up_en   = GPIO_PULLUP_DISABLE;
    gpio_config(&io);

    // 초기값: NOT READY, WiFi "연결됨" (LOW → STM32 wifi_conn=0)
    gpio_set_level(PIN_WIFI,    0);
    gpio_set_level(PIN_SPI_RDY, 0);

    // DMA 버퍼 할당
    s_rx_buf = (uint8_t *)heap_caps_malloc(FRAME_SIZE, MALLOC_CAP_DMA);
    if (!s_rx_buf) {
        Serial.println("FATAL: DMA malloc failed");
        while (1) delay(1000);
    }
    memset(s_rx_buf, 0, FRAME_SIZE);
    memset(s_tx_buf, 0, FRAME_SIZE);

    // SPI 버스 설정
    spi_bus_config_t bus = {};
    bus.mosi_io_num     = PIN_MOSI;
    bus.miso_io_num     = PIN_MISO;
    bus.sclk_io_num     = PIN_SCK;
    bus.quadwp_io_num   = -1;
    bus.quadhd_io_num   = -1;
    bus.max_transfer_sz = FRAME_SIZE;

    // SPI 슬레이브 설정 (Mode 0: CPOL=0, CPHA=0)
    spi_slave_interface_config_t slv = {};
    slv.mode          = 0;
    slv.spics_io_num  = PIN_CS;
    slv.queue_size    = 3;
    slv.flags         = 0;

    esp_err_t ret = spi_slave_initialize(SPI_HOST_DEV, &bus, &slv, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK) {
        Serial.printf("FATAL: SPI init failed (0x%x)\n", ret);
        while (1) delay(1000);
    }

    Serial.println("SPI slave OK. Waiting for STM32...");
    Serial.printf("PIN_CS=%d PIN_SCK=%d PIN_MOSI=%d PIN_MISO=%d\n",
                  PIN_CS, PIN_SCK, PIN_MOSI, PIN_MISO);
    Serial.printf("PIN_SPI_RDY=%d (→STM32 PB2)  PIN_WIFI=%d (→STM32 PB10)\n",
                  PIN_SPI_RDY, PIN_WIFI);
    set_spi_ready(true);  // STM32에게 수신 준비 알림
}

// ─────────────────────────────────────────────────────────────────────────
// loop
// ─────────────────────────────────────────────────────────────────────────
void loop()
{
    spi_slave_transaction_t trans = {};
    trans.length    = FRAME_SIZE * 8;  // 비트 단위
    trans.rx_buffer = s_rx_buf;
    trans.tx_buffer = s_tx_buf;

    // 2초 타임아웃으로 수신 대기
    static uint32_t wait_cnt = 0;
    Serial.printf("  [%lu] SPI 대기중...\n", ++wait_cnt);
    esp_err_t ret = spi_slave_transmit(SPI_HOST_DEV, &trans, pdMS_TO_TICKS(2000));

    if (ret == ESP_ERR_TIMEOUT) {
        Serial.println("  → TIMEOUT: STM32 신호 없음 (CS 미감지)");
        set_spi_ready(true);
        return;
    }

    if (ret != ESP_OK) {
        s_err++;
        Serial.printf("SPI ERR: 0x%x (err=%lu)\n", ret, (unsigned long)s_err);
        set_spi_ready(true);
        return;
    }

    // 수신 길이 확인
    size_t rx_bytes = trans.trans_len / 8;
    if (rx_bytes != FRAME_SIZE) {
        s_err++;
        Serial.printf("LEN ERR: got %u, expected %d\n", rx_bytes, FRAME_SIZE);
        set_spi_ready(true);
        return;
    }

    // 프레임 검증
    if (!verify_frame(s_rx_buf)) {
        s_err++;
        // 헤더 덤프 (디버깅용)
        Serial.printf("FRAME ERR: hdr=%02X %02X %02X %02X crc_got=%02X crc_exp=%02X\n",
            s_rx_buf[0], s_rx_buf[1], s_rx_buf[2], s_rx_buf[3],
            s_rx_buf[OFF_CRC],
            calc_xor_crc(s_rx_buf, FRAME_SIZE - 1));
        set_spi_ready(true);
        return;
    }

    s_ok++;
    print_telemetry(s_rx_buf);
    set_spi_ready(true);
}
