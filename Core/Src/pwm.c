#include "pwm.h"
#include "tim.h"
#include "common_defs.h"

#define PWM_ARR  99U  /* TIM2~4 ARR 값 (CubeMX 설정과 동기화) */

typedef struct {
    TIM_HandleTypeDef *htim;
    uint32_t           channel;
} PWM_Map_t;

static const PWM_Map_t s_pwm_map[CTRL_CH] = {
    { &htim2, TIM_CHANNEL_1 }, /* CH0 FOREARM_L */
    { &htim2, TIM_CHANNEL_2 }, /* CH1 FOREARM_R */
    { &htim3, TIM_CHANNEL_1 }, /* CH2 BICEPS_L  */
    { &htim3, TIM_CHANNEL_2 }, /* CH3 BICEPS_R  */
    { &htim4, TIM_CHANNEL_1 }, /* CH4 WAIST_L   */
    { &htim4, TIM_CHANNEL_2 }, /* CH5 WAIST_R   */
};

void BSP_PWM_Init(void)
{
    for (uint8_t i = 0U; i < CTRL_CH; i++) {
        __HAL_TIM_SET_COMPARE(s_pwm_map[i].htim, s_pwm_map[i].channel, 0U);
        HAL_TIM_PWM_Start(s_pwm_map[i].htim, s_pwm_map[i].channel);
    }
}

void BSP_PWM_SetDuty(uint8_t ch, float duty_pct)
{
    if (ch >= CTRL_CH)     { return; }
    if (duty_pct < 0.0f)   { duty_pct = 0.0f; }
    if (duty_pct > 100.0f) { duty_pct = 100.0f; }
    uint32_t ccr = (uint32_t)(duty_pct * (float)PWM_ARR / 100.0f);
    __HAL_TIM_SET_COMPARE(s_pwm_map[ch].htim, s_pwm_map[ch].channel, ccr);
}
