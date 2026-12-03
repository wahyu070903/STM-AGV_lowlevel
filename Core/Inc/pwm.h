/*
 * pwm.h
 *
 *  Created on: Nov 22, 2026
 *      Author: Orsted-793
 */

#ifndef INC_PWM_H_
#define INC_PWM_H_

#include "main.h"
#include "stm32f4xx_hal_tim.h"

static inline void pwm_write(TIM_HandleTypeDef *htim, uint32_t channel, int duty255){
    if (duty255 < 0)   duty255 = 0;
    if (duty255 > 255) duty255 = 255;

    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(htim);

    uint32_t compare = (arr * (uint32_t)duty255) / 255U;

    __HAL_TIM_SET_COMPARE(htim, channel, compare);
}

#endif /* INC_PWM_H_ */
