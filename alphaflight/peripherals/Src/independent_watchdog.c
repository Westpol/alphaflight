#include "independent_watchdog.h"


static IWDG_TypeDef *hiwdg;
static TIM_TypeDef *timx;

void IWDG_INIT(IWDG_TypeDef *hiwdg_ptr, TIM_TypeDef *tim_ptr){
    hiwdg = hiwdg_ptr;
    timx = tim_ptr;
    LL_TIM_EnableIT_UPDATE(timx);
}

uint32_t IWDG_RESET_COUNTER(const task_info_t* info){
    LL_IWDG_ReloadCounter(hiwdg);
    return 0;
}
void IWDG_DISABLE(void){
    LL_TIM_EnableCounter(timx);
}

void IWDG_ENABLE(void){
    LL_TIM_DisableCounter(timx);
}

void IWDG_RESET_COUNTER_INTERRUPT(void){
    LL_IWDG_ReloadCounter(hiwdg);
}