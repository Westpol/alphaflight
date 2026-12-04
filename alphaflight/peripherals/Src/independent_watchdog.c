#include "independent_watchdog.h"
#include "stm32h7xx_ll_tim.h"


static IWDG_HandleTypeDef* hiwdg;
static TIM_TypeDef* timx;

void IWDG_INIT(IWDG_HandleTypeDef *hiwdg_ptr, TIM_TypeDef *tim_ptr){
    hiwdg = hiwdg_ptr;
    timx = tim_ptr;
    LL_TIM_EnableIT_UPDATE(timx);
}

uint32_t IWDG_RESET_COUNTER(const task_info_t* info){
    HAL_IWDG_Refresh(hiwdg);
    return 0;
}
void IWDG_DISABLE(void){
    LL_TIM_EnableCounter(timx);
}

void IWDG_ENABLE(void){
    LL_TIM_DisableCounter(timx);
}

void IWDG_RESET_COUNTER_INTERRUPT(void){
    HAL_IWDG_Refresh(hiwdg);
}