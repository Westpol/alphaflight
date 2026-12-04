#include "flight_state.h"
#include "stm32h723xx.h"


static bool boot_iwdg_reset_flag = false;

bool FLIGHT_STATE_GET_BOOT_IWDG_RESET_FLAG(void){
    return boot_iwdg_reset_flag;
}

void FLIGHT_STATE_CHECK_IWDF_RESET_FLAG(void){
    boot_iwdg_reset_flag = (RCC->RSR & RCC_RSR_IWDG1RSTF) != 0;
}