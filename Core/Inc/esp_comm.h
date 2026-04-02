#ifndef __ESP_COMM_H
#define __ESP_COMM_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <string.h>
#include "main.h"
#include "comm_protocol.h"   /* TelemetryLoad_t */
#include "common_defs.h"     /* GPIO_WRITE_0/1 */

/* ── SPI 프레임 헤더 magic bytes ── */
#define ESP_SPI_HEADER_0  0xAAU
#define ESP_SPI_HEADER_1  0x55U
#define ESP_SPI_HEADER_2  0x00U
#define ESP_SPI_HEADER_3  0x00U

/* ── 프레임: header[4] + TelemetryLoad_t(234B) + crc_xor(1B) = 239B ── */
typedef struct __attribute__((packed)) {
    uint8_t         header[4];
    TelemetryLoad_t data;
    uint8_t         crc_xor;
} ESP_SPI_TxFrame_t;

/* compile-time 크기 검증 */
_Static_assert(sizeof(ESP_SPI_TxFrame_t) == (4U + TELEM_LOAD_SIZE + 1U),
               "ESP_SPI_TxFrame_t size mismatch");

/* ── CS 매크로 ── */
#define ESP_CS_Enable()   GPIO_WRITE_0(ESP_CS_GPIO_Port, ESP_CS_Pin)
#define ESP_CS_Disable()  GPIO_WRITE_1(ESP_CS_GPIO_Port, ESP_CS_Pin)

/* ── Public API ── */
void ESP_Comm_Init(void);
void ESP_Comm_Tick(void);
void ESP_Comm_GPIO0_Callback(uint8_t state);  /* EXTI: ESP_GPIO0 (PB2) spi_rx_ready */
void ESP_Comm_GPIO1_Callback(uint8_t state);  /* EXTI: ESP_GPIO1 (PB10) wifi_conn    */

#ifdef __cplusplus
}
#endif

#endif /* __ESP_COMM_H */
