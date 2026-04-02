#ifndef __DEBUG_H
#define __DEBUG_H

#ifdef __cplusplus
	extern "C" {
#endif

#include <stdint.h>

#define UART_DEBUG					(huart1)
#define UART_DEBUG_ADD				(&huart1)	//STM32 DEBUG
//#define UART_DEBUG					(huart4)
//#define UART_DEBUG_ADD				(&huart4)	//JETSON

//int _write(int file, char *ptr, int len);
//int _read(int file, char *ptr, int len);
int __io_putchar(int ch);
int __io_getchar(void);
int Debug_GetChar_NonBlocking(void);
int Debug_GetChar_NonBlocking_Num(void);

void DWT_Init(void);
void DWT_Start(void);
void DWT_Stop(void);
void delay_cycle(uint32_t cycles);
void delay_us(uint32_t us);
void delay_ms(uint32_t ms);

void Timer_Start(void);
void Timer_Stop(void);

//---------------------------------------------------------------------------------------------------------------------------------------------
// 에러 정보 구조체
typedef struct
{
    const char *function_name;
    const char *file_name;
    uint32_t line_number;
    int32_t error_code;
    const char *error_message;
} ErrorInfo;

// 콜백 함수 포인터 타입 정의
typedef void (*ErrorCallback)(ErrorInfo *error_info);

void RegisterErrorCallback(ErrorCallback callback);
void ReportError(const char *func, const char *file, uint32_t line, uint32_t error_code, const char *message);
void MyErrorCallback(ErrorInfo *error_info);
void MyErrorCallback_Msg(ErrorInfo *error_info);
void MyErrorCallback_Code_Msg(ErrorInfo *error_info);

// 매크로를 사용해 간편하게 에러 보고
#define REPORT_ERROR() ReportError(__FUNCTION__, __FILE__, __LINE__, 0U, "")
#define REPORT_ERROR_MSG(msg) ReportError(__FUNCTION__, __FILE__, __LINE__, 0U, msg)
#define REPORT_ERROR_CODE_MSG(code, msg) ReportError(__FUNCTION__, __FILE__, __LINE__, (uint32_t)code, msg)

//---------------------------------------------------------------------------------------------------------------------------------------------
// FIFO 텍스트 버퍼 설정
#define LOG_BUFFER_SIZE   128
#define MAX_LOG_MSG_LEN   256
#define UART_MAX_DELAY	100
		
// ---------------------- Binary FIFO item
typedef struct
{
	uint16_t len;						 // 유효 데이터 길이 (0 ~ MAX_LOG_MSG_LEN)
	uint8_t  data[MAX_LOG_MSG_LEN]; 	 // RAW 바이너리 또는 텍스트
} LogBinItem_t;

// ---------------------- Binary FIFO: RAW
typedef struct
{
	LogBinItem_t buffer[LOG_BUFFER_SIZE];
	volatile uint16_t head;
	volatile uint16_t tail;
	volatile uint16_t count;
} LogFifoBin_t;

// ---------------------- Text FIFO: TEXT
typedef struct
{
	char buffer[LOG_BUFFER_SIZE][MAX_LOG_MSG_LEN];
	char temp[MAX_LOG_MSG_LEN]; // vsnprintf
	volatile uint16_t head;
	volatile uint16_t tail;
	volatile uint16_t count;
} LogFifoText_t;

// 전역 FIFO 인스턴스
extern LogFifoText_t log_fifo_text;
extern LogFifoBin_t  log_fifo_bin;

// 초기화 (둘 다 초기화)
void LogFifo_Init(void);

// ---- TEXT PUSH/POP ----
// (1) 널종단 문자열 PUSH
uint8_t LogFifo_Push(const char *msg);
// (2) printf 스타일로 문자열 PUSH
uint8_t LogFifo_Pushf(const char *fmt, ...);
// (3) 문자열 POP (msg는 char[MAX_LOG_MSG_LEN] 버퍼)
uint8_t LogFifo_Pop(char *msg);

// ---- BINARY PUSH/POP ----
// RAW 바이너리 PUSH
uint8_t LogFifo_PushBin(const uint8_t *data, uint16_t len);
// RAW 바이너리 POP
uint8_t LogFifo_PopBin(uint8_t *data, uint16_t *len);

// ---- UART 송신 태스크 ----
void Log_Task(void);	  // text FIFO → UART
void Log_Task_Raw(void);  //bin FIFO → UART

#ifdef __cplusplus
	}
#endif

#endif /* __DEBUG_H */
