#include "flight_state.h"
#include "emergency_mode.h"
#include "stm32h723xx.h"

#define minimum_gps_sats 8

static bool boot_iwdg_reset_flag = false;
static uint32_t reset_flags = 0;
static FLIGHT_STATE flight_state = {.system_flags = 0, .flight_flags = 0, .boot_flags = 0, .arm_status = FLIGHT_STATE_DISARMED, .control_mode = FLIGHT_STATE_CONTROL_MODE_DIRECT_LAW};
static FLIGHT_STATE_GPS_HOME_POINT gps_home_point = {0};

static const uint8_t* mode_names[] = {(const uint8_t*)"Disarmed", (const uint8_t*)"Direct", (const uint8_t*)"FBW", (const uint8_t*)"AP", (const uint8_t*)"Emergency"};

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

void FLIGHT_STATE_SET_BOOT_FLAG(SYSTEM_BOOT_FLAG_OFFSETS flag_offset){
    flight_state.boot_flags |= ((uint32_t)1 << flag_offset);
}

void FLIGHT_STATE_RESET_BOOT_FLAG(SYSTEM_BOOT_FLAG_OFFSETS flag_offset){
    flight_state.boot_flags &= ~((uint32_t)1 << flag_offset);
}

void FLIGHT_STATE_SET_ARM_MODE(ARMING_STATUS flag){
    flight_state.arm_status = flag;
}

ARMING_STATUS FLIGHT_STATE_GET_ARM_MODE(void){
    return flight_state.arm_status;
}

void FLIGHT_STATE_SET_MODE(CONTROL_MODE mode){
    flight_state.control_mode = mode;
}

const uint8_t* FLIGHT_STATE_GET_MODE_NAME(void){
    if(flight_state.arm_status == FLIGHT_STATE_DISARMED) return mode_names[0];
    return mode_names[flight_state.control_mode + 1];
}

FLIGHT_STATE_RETURN_TYPE FLIGHT_STATE_SET_GPS_HOME(void){
    GPS_PROCESSED_T gps = GPS_GET_DATA();
    if(gps.status.num_sv < minimum_gps_sats) return FLIGHT_STATE_FAIL;

    gps_home_point.gps_home_point = gps;
    gps_home_point.home_point_set = 1;

    EMERGENCY_MODE_SET_GPS_HOME(gps);

    return FLIGHT_STATE_OKAY;
}

FLIGHT_STATE_RETURN_TYPE FLIGHT_STATE_PREFLIGHT_CHECK(void){
    GPS_PROCESSED_T gps = GPS_GET_DATA();
    if(gps.status.num_sv < minimum_gps_sats) return FLIGHT_STATE_FAIL;
    
}

FLIGHT_STATE_GPS_HOME_POINT FLIGHT_STATE_GET_GPS_HOME(void){
    return gps_home_point;
}