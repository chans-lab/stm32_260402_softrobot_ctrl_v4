#include <string.h>
#include "sma_actuator.h"
#include "sensors.h"
#include "pwm.h"
#include "emc2303.h"

/* ── 기본 PID 게인 ── */
#define DEFAULT_KP  5.0f
#define DEFAULT_KI  0.1f
#define DEFAULT_KD  0.5f

/*
 * SMA 채널 → 힘센서 인덱스 매핑
 * CH_FOREARM_L(0)/R(1), CH_BICEPS_L(2)/R(3)은 힘센서 있음
 * CH_WAIST_L(4)/R(5)는 힘센서 없음 (-1)
 */
static const int8_t s_force_idx[CTRL_CH] = {
    (int8_t)SENS_FOREARM_L,  /* CH_FOREARM_L = 0 */
    (int8_t)SENS_FOREARM_R,  /* CH_FOREARM_R = 1 */
    (int8_t)SENS_BICEPS_L,   /* CH_BICEPS_L  = 2 */
    (int8_t)SENS_BICEPS_R,   /* CH_BICEPS_R  = 3 */
    -1,                       /* CH_WAIST_L   = 4, 힘센서 없음 */
    -1,                       /* CH_WAIST_R   = 5, 힘센서 없음 */
};

static SMA_Controller_t s_ctrl;
static uint8_t s_fan_div = 0U;   /* 팬 I2C 갱신 10Hz 분주 카운터 */

/* ── Private prototypes ── */
static void    init_channels(void);
static void    update_temp_control(uint8_t ch, float dt);
static void    update_force_control(uint8_t ch, float dt);
static void    update_fan_control(uint8_t ch);
static void    safety_check(uint8_t ch);
static float   calc_fan_duty(float current_temp, float target_temp);
static void    set_pwm(uint8_t ch, float duty_pct);
static inline float clamp(float v, float lo, float hi);

/* ========== Public ========== */

void SMA_Init(uint32_t control_period_ms)
{
    memset(&s_ctrl, 0, sizeof(s_ctrl));
    s_ctrl.control_period_ms = control_period_ms;
    s_ctrl.initialized = 1U;
    init_channels();
    /* PWM 하드웨어 초기화는 main.c에서 BSP_PWM_Init()으로 이미 완료 */
}

void SMA_Update(void)
{
    if (!s_ctrl.initialized) { return; }

    float dt = (float)s_ctrl.control_period_ms / 1000.0f;

    for (uint8_t ch = 0U; ch < CTRL_CH; ch++) {
        SMA_Channel_t *c = &s_ctrl.channels[ch];

        /* 온도 읽기 */
        float t;
        if (Sensor_GetTemperature(ch, &t) == 0) {
            c->current_temp = t;
        }

        safety_check(ch);

        switch (c->mode) {
            case SMA_MODE_TEMP_CONTROL:
                update_temp_control(ch, dt);
                break;
            case SMA_MODE_FORCE_CONTROL:
                update_force_control(ch, dt);
                break;
            case SMA_MODE_OPEN_LOOP:
                /* 수동 제어 — SMA_SetPWM에서 직접 설정, 여기서 변경 없음 */
                break;
            case SMA_MODE_DISABLED:
            default:
                set_pwm(ch, 0.0f);
                c->pwm_duty = 0.0f;
                break;
        }

        c->last_update_ms = HAL_GetTick();
    }

    /* 팬 10Hz 갱신 (I2C blocking — main loop 컨텍스트에서만 호출) */
    s_fan_div++;
    if (s_fan_div >= FAN_UPDATE_DIVIDER) {
        s_fan_div = 0U;
        for (uint8_t ch = 0U; ch < CTRL_CH; ch++) {
            update_fan_control(ch);
        }
    }
}

void SMA_EmergencyStop(void)
{
    for (uint8_t ch = 0U; ch < CTRL_CH; ch++) {
        s_ctrl.channels[ch].mode     = SMA_MODE_DISABLED;
        s_ctrl.channels[ch].pwm_duty = 0.0f;
        s_ctrl.channels[ch].fan_duty = 0.0f;
        set_pwm(ch, 0.0f);
        Fan6_SetDuty(ch, 0.0f);
    }
}

int32_t SMA_SetMode(uint8_t ch, SMA_Mode_t mode)
{
    if (ch >= CTRL_CH) { return -1; }

    /* CH_WAIST_L/R: TEMP_CONTROL 또는 DISABLED만 허용 */
    if (IS_TEMP_ONLY_CH(ch) &&
        mode != SMA_MODE_TEMP_CONTROL &&
        mode != SMA_MODE_DISABLED) {
        return -1;
    }

    SMA_Channel_t *c = &s_ctrl.channels[ch];
    if (c->mode != mode) {
        SMA_PID_Reset(&c->pid);
        if (mode == SMA_MODE_DISABLED) {
            set_pwm(ch, 0.0f);
            c->pwm_duty = 0.0f;
        }
    }
    c->mode = mode;
    return 0;
}

int32_t SMA_SetPWM(uint8_t ch, float duty_pct)
{
    if (ch >= CTRL_CH) { return -1; }
    SMA_Channel_t *c = &s_ctrl.channels[ch];
    if (c->mode != SMA_MODE_OPEN_LOOP) { return -1; }
    if (c->overtemp_flag)              { return -1; }

    duty_pct = clamp(duty_pct, SMA_PWM_MIN, SMA_PWM_MAX);
    c->pwm_duty = duty_pct;
    set_pwm(ch, duty_pct);
    return 0;
}

int32_t SMA_SetTargetTemp(uint8_t ch, float temp_c)
{
    if (ch >= CTRL_CH) { return -1; }
    if (temp_c < 0.0f || temp_c > SMA_TEMP_MAX_SAFE) { return -1; }

    s_ctrl.channels[ch].target_temp = temp_c;
    if (s_ctrl.channels[ch].mode != SMA_MODE_TEMP_CONTROL) {
        SMA_SetMode(ch, SMA_MODE_TEMP_CONTROL);
    }
    return 0;
}

int32_t SMA_SetTargetForce(uint8_t ch, float force_n)
{
    if (ch >= CTRL_CH)     { return -1; }
    if (IS_TEMP_ONLY_CH(ch)) { return -1; }  /* WAIST: 힘센서 없음 */
    if (force_n < 0.0f)    { return -1; }

    s_ctrl.channels[ch].target_force = force_n;
    if (s_ctrl.channels[ch].mode != SMA_MODE_FORCE_CONTROL) {
        SMA_SetMode(ch, SMA_MODE_FORCE_CONTROL);
    }
    return 0;
}

int32_t SMA_SetPIDGains(uint8_t ch, float kp, float ki, float kd)
{
    if (ch >= CTRL_CH) { return -1; }
    SMA_Channel_t *c = &s_ctrl.channels[ch];
    c->pid.kp = kp;
    c->pid.ki = ki;
    c->pid.kd = kd;
    c->pid.integral = 0.0f;
    return 0;
}

int32_t SMA_GetTemp(uint8_t ch, float *temp_c)
{
    if (ch >= CTRL_CH || temp_c == NULL) { return -1; }
    *temp_c = s_ctrl.channels[ch].current_temp;
    return 0;
}

int32_t SMA_GetPWM(uint8_t ch, float *duty_pct)
{
    if (ch >= CTRL_CH || duty_pct == NULL) { return -1; }
    *duty_pct = s_ctrl.channels[ch].pwm_duty;
    return 0;
}

uint8_t SMA_IsOverTemp(uint8_t ch)
{
    if (ch >= CTRL_CH) { return 1U; }
    return s_ctrl.channels[ch].overtemp_flag;
}

int32_t SMA_SetFanAutoControl(uint8_t ch, uint8_t enable)
{
    if (ch >= CTRL_CH) { return -1; }
    s_ctrl.channels[ch].fan_auto_enable = enable ? 1U : 0U;
    if (!enable) {
        s_ctrl.channels[ch].fan_duty = 0.0f;
        Fan6_SetDuty(ch, 0.0f);
    }
    return 0;
}

int32_t SMA_SetFanDuty(uint8_t ch, float duty_pct)
{
    if (ch >= CTRL_CH) { return -1; }
    SMA_Channel_t *c = &s_ctrl.channels[ch];
    if (c->fan_auto_enable) { return -1; }  /* 자동모드 중엔 수동 불가 */
    duty_pct = clamp(duty_pct, 0.0f, 100.0f);
    c->fan_duty = duty_pct;
    Fan6_SetDuty(ch, duty_pct);
    return 0;
}

int32_t SMA_GetFanDuty(uint8_t ch, float *duty_pct)
{
    if (ch >= CTRL_CH || duty_pct == NULL) { return -1; }
    *duty_pct = s_ctrl.channels[ch].fan_duty;
    return 0;
}

const SMA_Channel_t *SMA_GetChannelState(uint8_t ch)
{
    if (ch >= CTRL_CH) { return NULL; }
    return &s_ctrl.channels[ch];
}

float SMA_PID_Compute(SMA_PID_t *pid, float setpoint, float measurement, float dt)
{
    if (pid == NULL || dt <= 0.0f) { return 0.0f; }

    float error = setpoint - measurement;

    pid->integral += error * dt;
    pid->integral = clamp(pid->integral, -SMA_MAX_INTEGRAL, SMA_MAX_INTEGRAL);

    float derivative = (error - pid->prev_error) / dt;
    float output = pid->kp * error
                 + pid->ki * pid->integral
                 + pid->kd * derivative;

    output = clamp(output, pid->output_min, pid->output_max);
    pid->prev_error = error;
    return output;
}

void SMA_PID_Reset(SMA_PID_t *pid)
{
    if (pid == NULL) { return; }
    pid->integral   = 0.0f;
    pid->prev_error = 0.0f;
}

/* ========== Private ========== */

static void init_channels(void)
{
    for (uint8_t ch = 0U; ch < CTRL_CH; ch++) {
        SMA_Channel_t *c = &s_ctrl.channels[ch];
        c->mode             = SMA_MODE_DISABLED;
        c->target_temp      = 0.0f;
        c->current_temp     = 0.0f;
        c->pwm_duty         = 0.0f;
        c->target_force     = 0.0f;
        c->overtemp_flag    = 0U;
        c->sensor_fault     = 0U;
        c->fan_duty         = 0.0f;
        c->fan_auto_enable  = 1U;   /* 기본값: 자동 팬 제어 */
        c->last_update_ms   = 0U;
        c->pid.kp           = DEFAULT_KP;
        c->pid.ki           = DEFAULT_KI;
        c->pid.kd           = DEFAULT_KD;
        c->pid.integral     = 0.0f;
        c->pid.prev_error   = 0.0f;
        c->pid.output_min   = SMA_PWM_MIN;
        c->pid.output_max   = SMA_PWM_MAX;
    }
}

static void safety_check(uint8_t ch)
{
    SMA_Channel_t *c = &s_ctrl.channels[ch];

    /* 센서 미연결/이상: SMA_TEMP_MIN_VALID 미만 → fault */
    if (c->current_temp < SMA_TEMP_MIN_VALID) {
        if (!c->sensor_fault) {
            c->sensor_fault = 1U;
            set_pwm(ch, 0.0f);
            c->pwm_duty = 0.0f;
        }
    } else {
        c->sensor_fault = 0U;
    }

    /* 위험 온도 → overtemp 차단 */
    if (c->current_temp >= SMA_TEMP_MAX_CRIT) {
        if (!c->overtemp_flag) {
            c->overtemp_flag = 1U;
            set_pwm(ch, 0.0f);
            c->pwm_duty = 0.0f;
        }
    } else if (c->current_temp < (SMA_TEMP_MAX_SAFE - 5.0f)) {
        c->overtemp_flag = 0U;  /* 안전 온도 복귀 */
    }
}

static void update_temp_control(uint8_t ch, float dt)
{
    SMA_Channel_t *c = &s_ctrl.channels[ch];

    if (c->overtemp_flag || c->sensor_fault || c->target_temp <= 0.0f) {
        set_pwm(ch, 0.0f);
        c->pwm_duty = 0.0f;
        return;
    }

    /* 목표 온도의 40% 이하 → 프리히트 (풀듀티) */
    if (c->current_temp < (SMA_PREHEAT_RATIO * c->target_temp)) {
        SMA_PID_Reset(&c->pid);
        c->pwm_duty = SMA_PWM_MAX;
        set_pwm(ch, SMA_PWM_MAX);
        return;
    }

    float output = SMA_PID_Compute(&c->pid, c->target_temp, c->current_temp, dt);
    c->pwm_duty = output;
    set_pwm(ch, output);
}

static void update_force_control(uint8_t ch, float dt)
{
    SMA_Channel_t *c = &s_ctrl.channels[ch];

    if (c->overtemp_flag || c->sensor_fault) {
        set_pwm(ch, 0.0f);
        c->pwm_duty = 0.0f;
        return;
    }

    int8_t fidx = s_force_idx[ch];
    if (fidx < 0) {
        /* 힘센서 없는 채널 — FORCE_CONTROL 불가 */
        set_pwm(ch, 0.0f);
        c->pwm_duty = 0.0f;
        return;
    }

    uint16_t raw_force = 0U;
    Sensor_GetForce((SensorForceIdx_t)fidx, &raw_force);
    float current_force = (float)raw_force / 100.0f;  /* TODO: 캘리브레이션 적용 */

    float output = SMA_PID_Compute(&c->pid, c->target_force, current_force, dt);
    c->pwm_duty = output;
    set_pwm(ch, output);
}

static void update_fan_control(uint8_t ch)
{
    SMA_Channel_t *c = &s_ctrl.channels[ch];
    if (!c->fan_auto_enable) { return; }

    float duty = 0.0f;
    if (c->mode != SMA_MODE_DISABLED && c->target_temp > 0.0f) {
        duty = calc_fan_duty(c->current_temp, c->target_temp);
    }
    c->fan_duty = duty;
    Fan6_SetDuty(ch, duty);
}

static float calc_fan_duty(float current_temp, float target_temp)
{
    float delta = current_temp - target_temp;
    if (delta <= FAN_TEMP_DIFF_OFF)  { return 0.0f; }
    if (delta >= FAN_TEMP_DIFF_FULL) { return FAN_DUTY_MAX; }
    float duty = FAN_DUTY_MIN + (delta - FAN_TEMP_DIFF_OFF) * FAN_P_GAIN;
    return clamp(duty, FAN_DUTY_MIN, FAN_DUTY_MAX);
}

static void set_pwm(uint8_t ch, float duty_pct)
{
    BSP_PWM_SetDuty(ch, duty_pct);
}

static inline float clamp(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}
