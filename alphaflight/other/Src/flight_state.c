#include "flight_state.h"
#include "stm32h723xx.h"


static bool boot_iwdg_reset_flag = false;

static uint32_t reset_flags = 0;

bool FLIGHT_STATE_GET_BOOT_IWDG_RESET_FLAG(void){
    return boot_iwdg_reset_flag;
}

void FLIGHT_STATE_CHECK_RESET_FLAGS(void){
    // get and reset reset flags
    reset_flags = RCC->RSR;
    RCC->RSR = RCC_RSR_RMVF;

    // get important flags
    boot_iwdg_reset_flag = (reset_flags & RCC_RSR_IWDG1RSTF) != 0;
}