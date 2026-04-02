#ifndef __PWM_H__
#define __PWM_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* TIM_CLK=275MHz, PSC=54, ARR=99 → 50kHz PWM
 * 채널 매핑:
 *   CH0 FOREARM_L : TIM2 CH1  PA15
 *   CH1 FOREARM_R : TIM2 CH2  PB3
 *   CH2 BICEPS_L  : TIM3 CH1  PB4
 *   CH3 BICEPS_R  : TIM3 CH2  PB5
 *   CH4 WAIST_L   : TIM4 CH1  PB6
 *   CH5 WAIST_R   : TIM4 CH2  PB7
 */

void BSP_PWM_Init(void);
void BSP_PWM_SetDuty(uint8_t ch, float duty_pct);

#ifdef __cplusplus
}
#endif

#endif /* __PWM_H__ */
