#ifndef __SMA_ACTUATOR_H
#define __SMA_ACTUATOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "common_defs.h"   /* SMA_Mode_t, CTRL_CH, CH_* */

/* ── 안전 한계 ── */
#define SMA_TEMP_MAX_SAFE     100.0f   /* 안전 최대 온도 (°C) */
#define SMA_TEMP_MAX_CRIT     120.0f   /* 위험 온도 — 즉시 차단 */
#define SMA_TEMP_MIN_VALID     10.0f   /* 센서 유효 최소 온도 (미만 = 미연결) */
#define SMA_PWM_MAX           100.0f
#define SMA_PWM_MIN             0.0f
#define SMA_PREHEAT_RATIO       0.4f   /* 목표 온도의 40% 이하 → 풀듀티 프리히트 */
#define SMA_MAX_INTEGRAL       50.0f   /* PID 적분 windup 제한 */

/* ── 팬 제어 ── */
#define FAN_TEMP_DIFF_FULL    6.0f    /* ΔT ≥ 6°C → 팬 100% */
#define FAN_TEMP_DIFF_OFF     2.0f    /* ΔT ≤ 2°C → 팬 OFF */
#define FAN_P_GAIN           20.0f    /* ΔT × 20 → duty (%) */
#define FAN_DUTY_MIN         30.0f
#define FAN_DUTY_MAX        100.0f
#define FAN_UPDATE_DIVIDER   10U      /* 100Hz 기준 10분주 = 10Hz I2C 갱신 */

/* CH_WAIST_L/R는 힘센서 없음 — 온도제어 전용 */
#define IS_TEMP_ONLY_CH(ch)  ((ch) >= CH_WAIST_L)

/* ── PID ── */
typedef struct {
    float kp, ki, kd;
    float integral;
    float prev_error;
    float output_min;
    float output_max;
} SMA_PID_t;

/* ── 채널 상태 ── */
typedef struct {
    SMA_Mode_t mode;
    float target_temp;
    float current_temp;
    float pwm_duty;
    float target_force;
    SMA_PID_t pid;
    uint8_t overtemp_flag;
    uint8_t sensor_fault;
    float fan_duty;
    uint8_t fan_auto_enable;
    uint32_t last_update_ms;
} SMA_Channel_t;

/* ── 컨트롤러 전역 상태 ── */
typedef struct {
    SMA_Channel_t channels[CTRL_CH];
    uint32_t control_period_ms;
    uint8_t  initialized;
} SMA_Controller_t;

/* ── Public API ── */
void    SMA_Init(uint32_t control_period_ms);
void    SMA_Update(void);
void    SMA_EmergencyStop(void);

int32_t SMA_SetMode(uint8_t ch, SMA_Mode_t mode);
int32_t SMA_SetPWM(uint8_t ch, float duty_pct);
int32_t SMA_SetTargetTemp(uint8_t ch, float temp_c);
int32_t SMA_SetTargetForce(uint8_t ch, float force_n);
int32_t SMA_SetPIDGains(uint8_t ch, float kp, float ki, float kd);

int32_t SMA_GetTemp(uint8_t ch, float *temp_c);
int32_t SMA_GetPWM(uint8_t ch, float *duty_pct);
uint8_t SMA_IsOverTemp(uint8_t ch);

int32_t SMA_SetFanAutoControl(uint8_t ch, uint8_t enable);
int32_t SMA_SetFanDuty(uint8_t ch, float duty_pct);
int32_t SMA_GetFanDuty(uint8_t ch, float *duty_pct);

const SMA_Channel_t *SMA_GetChannelState(uint8_t ch);

/* ── PID 유틸 (내부/외부 공용) ── */
float SMA_PID_Compute(SMA_PID_t *pid, float setpoint, float measurement, float dt);
void  SMA_PID_Reset(SMA_PID_t *pid);

#ifdef __cplusplus
}
#endif

#endif /* __SMA_ACTUATOR_H */
