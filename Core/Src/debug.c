#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdarg.h>

#include "cmsis_gcc.h"
//#include "stm32g4xx_hal.h"
#include "stm32h5xx_hal.h"
//#include "stm32h7xx_hal.h"

//#include "common_defs.h"
#include "debug.h"

extern UART_HandleTypeDef UART_DEBUG;

uint32_t sysclk;
float cycles_per_us,  us_per_cycles;
volatile uint32_t time_tick;
volatile uint32_t time_dwt;

// 콜백 함수 저장용 전역 변수
static ErrorCallback error_callback = NULL;

//---------------------------------------------------------------------------------------------------------------------------------------------
#define HAL_UART_MAX_DELAY 10

//int _write(int file, char *ptr, int len)
//{
//    HAL_UART_Transmit(UART_DEBUG_ADD, (uint8_t *)ptr, len, HAL_UART_MAX_DELAY);
//    return len;
//}
//
//int _read(int file, char *ptr, int len)
//{
//    int DataIdx = 0;
//    uint8_t receivedChar;
//
//    for (DataIdx = 0; DataIdx < len; DataIdx++)
//    {
//        HAL_UART_Receive(UART_DEBUG_ADD, &receivedChar, 1, HAL_MAX_DELAY);
//        ptr[DataIdx] = receivedChar;
//        if (receivedChar == '\n' || receivedChar == '\r') // Enter Ű ó��
//        {
//            ptr[DataIdx] = '\0';
//			HAL_UART_Transmit(UART_DEBUG_ADD, (uint8_t *)"\r\n", 2, HAL_MAX_DELAY);
//            return DataIdx;
//        }
//    }
//    return DataIdx;
//}

int __io_putchar(int ch)
{
	if(HAL_UART_Transmit(UART_DEBUG_ADD, (uint8_t *)&ch, 1, 10) != HAL_OK)
		return -1;
	return ch;
}

int __io_getchar(void)
{
	char data[4];
	uint8_t ch, len = 1;

	while(HAL_UART_Receive(UART_DEBUG_ADD, &ch, 1, 10) != HAL_OK);

	memset(data, 0x00, 4);
	switch(ch)
	{
		case '\r':
		case '\n':
			len = 2;
			sprintf(data, "\r\n");
			break;

		case '\b':
		case 0x7F:
			len = 3;
			sprintf(data, "\b \b");
			break;

		default:
			data[0] = ch;
			break;
	}
	HAL_UART_Transmit(UART_DEBUG_ADD, (uint8_t *)data, len, 10);
	return ch;
}

// 0 이상 : 수신한 문자, -1 : 아직 들어온 문자 없음
int Debug_GetChar_NonBlocking(void)
{
    uint8_t ch;
    // timeout = 0 으로 두면, 수신 버퍼에 데이터가 없으면 바로 HAL_TIMEOUT 리턴
    if (HAL_UART_Receive(UART_DEBUG_ADD, &ch, 1, 0) == HAL_OK)
    {
        // 원하면 에코도 가능
        HAL_UART_Transmit(UART_DEBUG_ADD, &ch, 1, 10);
        return (int)ch;
    }
    else
    {
        return -1;
    }
}

int Debug_GetChar_NonBlocking_Num(void)
{
    uint8_t ch;
	static uint16_t count_invalid = 0;
	
    // timeout = 0 으로 두면, 수신 버퍼에 데이터가 없으면 바로 HAL_TIMEOUT 리턴
    if (HAL_UART_Receive(UART_DEBUG_ADD, &ch, 1, 0) == HAL_OK)
    {
        // 원하면 에코도 가능
        HAL_UART_Transmit(UART_DEBUG_ADD, &ch, 1, 10);

		if (ch < 0 || ch == '\r' || ch == '\n' || ch < '0' || ch > '9')
		{
			printf("Invalid input: %c\r\n", (char)ch);
			count_invalid++;
			return -1;
		}
		
		// 숫자 입력
		return (int)(ch - '0');
    }
    else
    {
        return -1;
    }
}

//---------------------------------------------------------------------------------------------------------------------------------------------
void DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

//	DWT->LAR = 0xC5ACCE55;
	
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
//	DWT->CTRL &= ~DWT_CTRL_CYCCNTENA_Msk; /* Disable counter */

	__DSB(); __ISB();
//	sysclk = HAL_RCC_GetSysClockFreq();
	sysclk         = SystemCoreClock;
	cycles_per_us = sysclk/1000000.0f;
	us_per_cycles = 1000000.0f/sysclk;

	printf("\r\nSYSCLK = %lu MHz\r\n", sysclk/1000000u);
}

void DWT_Start(void)
{
	time_dwt = DWT->CYCCNT;
//	DWT->CYCCNT = 0; /* Clear count of clock cycles */
//	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk; /* Enable counter */
}

void DWT_Stop(void)
{
	uint32_t elapsed_cycle = DWT->CYCCNT - time_dwt;
//	DWT->CTRL &= ~DWT_CTRL_CYCCNTENA_Msk; /* Disable counter */
//  	volatile uint32_t elapsed_cycle = DWT->CYCCNT; /* Read count of clock cycles */
	
	float elapsed_time_us = (float)elapsed_cycle / cycles_per_us;
//	printf("Elapsed Cycle: %lu, Elapsed time: %.3f us\r\n", elapsed_cycle, elapsed_time_us);

	LogFifo_Pushf("[DWT] %.3f us\r\n", elapsed_time_us);
}

void delay_cycle(uint32_t cycles)
{
    uint32_t start = DWT->CYCCNT;
    while ((DWT->CYCCNT - start) < cycles);
}

void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t delay_cycles = us * cycles_per_us;
    while ((DWT->CYCCNT - start) < delay_cycles);
}

void delay_ms(uint32_t ms)
{
    while (ms--)
        delay_us(1000);
}

void Timer_Start(void)
{
    time_tick = HAL_GetTick();
//    printf("Timer started at %lu ms\r\n", time_tick);
}

void Timer_Stop(void)
{
    uint32_t current_tick = HAL_GetTick();
    uint32_t elapsed_ms = current_tick - time_tick;
//	printf("Timer stopped at %lu ms\r\n", current_tick);
//    printf("Elapsed time: %lu ms\r\n", elapsed_ms);

	LogFifo_Pushf("[SYSTICK] %lu ms\r\n", elapsed_ms);
}

//---------------------------------------------------------------------------------------------------------------------------------------------
// 콜백 함수 등록
void RegisterErrorCallback(ErrorCallback callback)
{
    error_callback = callback;
}

// 에러 보고 함수
void ReportError(const char *func, const char *file, uint32_t line, uint32_t error_code, const char *message)
{
    if (error_callback != NULL) {
        ErrorInfo error_info = {
            .function_name = func,
            .file_name = file,
            .line_number = line,
            .error_code = error_code,
            .error_message = message
        };
        error_callback(&error_info);
    }
}

void MyErrorCallback(ErrorInfo *error_info)
{
    printf("Error!!\r\nFunction: %s\r\n", error_info->function_name);
    printf("File: %s, Line: %lu\r\n", error_info->file_name, error_info->line_number);
}

// 버전 1 콜백: 함수, 파일, 라인, 에러 메시지 출력
void MyErrorCallback_Msg(ErrorInfo *error_info)
{
    printf("Error!!\r\nFunction: %s\r\n", error_info->function_name);
    printf("File: %s, Line: %lu\r\n", error_info->file_name, error_info->line_number);
    printf("Message: %s\r\n", error_info->error_message);
}

// 버전 2 콜백: 함수, 파일, 라인, 에러 코드 출력
void MyErrorCallback_Code_Msg(ErrorInfo *error_info)
{
    printf("Error!!\r\nFunction: %s\r\n", error_info->function_name);
    printf("File: %s, Line: %lu\r\n", error_info->file_name, error_info->line_number);
    printf("Error Code: %ld, Message: %s\n", error_info->error_code, error_info->error_message);
}

//---------------------------------------------------------------------------------------------------------------------------------------------
// 전역 FIFO 인스턴스
LogFifoText_t log_fifo_text;
LogFifoBin_t  log_fifo_bin;

//-------------------------------------
// 공통: 초기화
//-------------------------------------
void LogFifo_Init(void)
{
    // Text FIFO
    log_fifo_text.head  = 0;
    log_fifo_text.tail  = 0;
    log_fifo_text.count = 0;

    // Binary FIFO
    log_fifo_bin.head  = 0;
    log_fifo_bin.tail  = 0;
    log_fifo_bin.count = 0;
}

//======================================================================
// TEXT FIFO 구현부

// 문자열 PUSH (널종단 문자열)
uint8_t LogFifo_Push(const char *msg)
{
    if (msg == NULL)
        return -1;

    // 오버플로우 검사
    if (log_fifo_text.count >= LOG_BUFFER_SIZE)
        return -1;  // full

    uint16_t idx = log_fifo_text.head;

    // 문자열 복사
    size_t len = strnlen(msg, MAX_LOG_MSG_LEN - 1);
    memcpy(log_fifo_text.buffer[idx], msg, len);
    log_fifo_text.buffer[idx][len] = '\0';

    // head/count 갱신
    log_fifo_text.head = (uint16_t)((log_fifo_text.head + 1U) % LOG_BUFFER_SIZE);
    log_fifo_text.count++;

    return 0;
}

// printf 스타일 PUSH
uint8_t LogFifo_Pushf(const char *fmt, ...)
{
    if (fmt == NULL)
        return -1;

    // 먼저 temp 버퍼에 포맷팅
    va_list ap;
    va_start(ap, fmt);
    uint16_t n = vsnprintf(log_fifo_text.temp, MAX_LOG_MSG_LEN, fmt, ap);
    va_end(ap);

    if (n < 0)
        return -1;
    if (n >= MAX_LOG_MSG_LEN)
        n = MAX_LOG_MSG_LEN - 1;

    log_fifo_text.temp[n] = '\0';

    // 결과 문자열을 FIFO에 PUSH
    return LogFifo_Push(log_fifo_text.temp);
}

// 문자열 POP
uint8_t LogFifo_Pop(char *msg)
{
    if (msg == NULL)
        return -1;

    uint16_t idx;
    char *src;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (log_fifo_text.count == 0)
    {
        __set_PRIMASK(primask);
        return -1;
    }

    idx = log_fifo_text.tail;
    src = log_fifo_text.buffer[idx];

    log_fifo_text.tail = (uint16_t)((log_fifo_text.tail + 1U) % LOG_BUFFER_SIZE);
    log_fifo_text.count--;

    __set_PRIMASK(primask);

    // 여기서 IRQ 다시 활성화된 상태로 문자열 길이/복사
    size_t len = strnlen(src, MAX_LOG_MSG_LEN - 1);
    memcpy(msg, src, len);
    msg[len] = '\0';

    return 0;
}

//======================================================================
// BINARY FIFO 구현부

// 외부용: RAW 바이너리 PUSH
uint8_t LogFifo_PushBin(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0)
        return 0;

    if (len > MAX_LOG_MSG_LEN)
        len = MAX_LOG_MSG_LEN;

    if (log_fifo_bin.count >= LOG_BUFFER_SIZE)
        return -1; // full

    uint16_t idx = log_fifo_bin.head;

    memcpy(log_fifo_bin.buffer[idx].data, data, len);
    log_fifo_bin.buffer[idx].len = len;

    log_fifo_bin.head = (uint16_t)((log_fifo_bin.head + 1U) % LOG_BUFFER_SIZE);
    log_fifo_bin.count++;

    return 0;
}

// RAW 바이너리 POP
uint8_t LogFifo_PopBin(uint8_t *data, uint16_t *len)
{
    uint16_t idx;
    uint16_t item_len;

    if (data == NULL || len == NULL)
        return -1;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (log_fifo_bin.count == 0)
    {
        __set_PRIMASK(primask);
        return -1;
    }

    idx      = log_fifo_bin.tail;
    item_len = log_fifo_bin.buffer[idx].len;

    if (item_len > MAX_LOG_MSG_LEN)
        item_len = MAX_LOG_MSG_LEN;

    log_fifo_bin.tail = (uint16_t)((log_fifo_bin.tail + 1U) % LOG_BUFFER_SIZE);
    log_fifo_bin.count--;

    __set_PRIMASK(primask);

    memcpy(data, log_fifo_bin.buffer[idx].data, item_len);
    *len = item_len;

    return 0;
}

//======================================================================
// UART 송신 태스크

// 텍스트 FIFO → UART
void Log_Task(void)
{
    // 내부 temp 버퍼 재활용
    if (LogFifo_Pop(log_fifo_text.temp) == 0)
    {
        size_t len = strnlen(log_fifo_text.temp, MAX_LOG_MSG_LEN);
        if (len > 0)
        {
            HAL_UART_Transmit(UART_DEBUG_ADD, (uint8_t *)log_fifo_text.temp,  (uint16_t)len,  UART_MAX_DELAY);
        }
    }
}

// 바이너리 FIFO → UART (RAW 그대로)
void Log_Task_Raw(void)
{
    uint8_t buf[MAX_LOG_MSG_LEN];
    uint16_t len;

    while (LogFifo_PopBin(buf, &len) == 0)
    {
        if (len > 0)
        {
            HAL_UART_Transmit(UART_DEBUG_ADD, buf, len, UART_MAX_DELAY);
        }
    }
}

