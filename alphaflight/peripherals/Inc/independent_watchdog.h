#ifndef INDEPENDENT_WATCHDOG_H
#define INDEPENDENT_WATCHDOG_H

#include "common.h"
#include "scheduler.h"

#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_iwdg.h"
#include "stm32h7xx_ll_tim.h"
#include "stm32h723xx.h"

void IWDG_INIT(IWDG_HandleTypeDef *hiwdg_ptr, TIM_TypeDef *tim_ptr);

uint32_t IWDG_RESET_COUNTER(const task_info_t* info);
void IWDG_DISABLE(void);
void IWDG_ENABLE(void);
void IWDG_RESET_COUNTER_INTERRUPT(void);

#endif