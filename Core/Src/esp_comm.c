#include "esp_comm.h"
#include "spi.h"         /* hspi1 */
#include <stdio.h>

/* ── 내부 상태 ── */
static volatile uint8_t  s_spi_rx_ready = 0U;  /* ESP_GPIO0 (PB2)  */
static volatile uint8_t  s_wifi_conn    = 0U;  /* ESP_GPIO1 (PB10) */
static ESP_SPI_TxFrame_t s_tx_frame;
static uint8_t           s_rx_buf[sizeof(ESP_SPI_TxFrame_t)];

/* ── XOR CRC (레거시 동일) ── */
static uint8_t esp_xor_crc(const uint8_t *data, uint16_t len)
{
    uint8_t crc = 0x00U;
    for (uint16_t i = 0U; i < len; i++) {
        crc ^= data[i];
    }
    return crc;
}

/* ── Public ── */

void ESP_Comm_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* ESP_CS (PC4): CubeMX가 IT_RISING으로 잘못 설정 → OUTPUT_PP로 재설정 */
    GPIO_InitStruct.Pin   = ESP_CS_Pin;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(ESP_CS_GPIO_Port, &GPIO_InitStruct);
    ESP_CS_Disable();  /* 초기값: HIGH = inactive */

    /* ESP_GPIO0/GPIO1 (PB2/PB10): RISING만 → RISING_FALLING으로 재설정 */
    GPIO_InitStruct.Pin  = ESP_GPIO0_Pin | ESP_GPIO1_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* 핀 현재 상태로 초기값 설정 */
    s_spi_rx_ready = (uint8_t)HAL_GPIO_ReadPin(ESP_GPIO0_GPIO_Port, ESP_GPIO0_Pin);
    s_wifi_conn    = (uint8_t)HAL_GPIO_ReadPin(ESP_GPIO1_GPIO_Port, ESP_GPIO1_Pin);

    /* 프레임 초기화 */
    memset(&s_tx_frame, 0, sizeof(s_tx_frame));
    s_tx_frame.header[0] = ESP_SPI_HEADER_0;
    s_tx_frame.header[1] = ESP_SPI_HEADER_1;
    s_tx_frame.header[2] = ESP_SPI_HEADER_2;
    s_tx_frame.header[3] = ESP_SPI_HEADER_3;
}

/* main loop 전용 — ISR에서 호출 금지 (블로킹 SPI 전송) */
void ESP_Comm_Tick(void)
{
    /* 전송 조건: wifi_conn=0(연결됨) AND spi_rx_ready=1(수신 준비) */
#if (ESP_COMM_BYPASS_HANDSHAKE == 0U)
    if (s_wifi_conn != 0U || s_spi_rx_ready == 0U) { return; }
#endif

    /* 데이터 채움 */
    Comm_BuildFullFrame(&s_tx_frame.data);

    /* XOR CRC: header + data 포함, crc_xor 자신 제외 */
    s_tx_frame.crc_xor = esp_xor_crc((const uint8_t *)&s_tx_frame,
                                       sizeof(ESP_SPI_TxFrame_t) - 1U);

    /* 블로킹 전송 (레거시 동일) */
    ESP_CS_Enable();
    if (HAL_SPI_TransmitReceive(&hspi1,
                                 (uint8_t *)&s_tx_frame,
                                 s_rx_buf,
                                 (uint16_t)sizeof(ESP_SPI_TxFrame_t),
                                 10U) != HAL_OK) {
        printf("WARN: ESP SPI TX failed\r\n");
    }
    ESP_CS_Disable();
}

void ESP_Comm_GPIO0_Callback(uint8_t state)
{
    s_spi_rx_ready = state;
}

void ESP_Comm_GPIO1_Callback(uint8_t state)
{
    s_wifi_conn = state;
}
