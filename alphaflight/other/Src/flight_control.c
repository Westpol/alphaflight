#include "flight_control.h"
#include "crossfire.h"
#include "dshot.h"
#include "servo.h"
#include "status_led.h"
#include "logger.h"
#include "mixer.h"
#include "gps.h"
#include "flight_state.h"

static bool logging = false;
static uint16_t last_throttle = 0;

uint32_t FC_DIRECT_LAW(const task_info_t* task){
    CRSF_CHANNELS_T crsf = CRSF_GET_CHANNELS_DATA();

    // arming logic
    if(crsf.channel[4] > 1800){
        if(FLIGHT_STATE_GET_ARM_MODE() != FLIGHT_STATE_ARMED){  // only run arm checks if not already armed
            if(FLIGHT_STATE_GET_ARM_MODE() != FLIGHT_STATE_ARMING_FAILED && crsf.channel_raw[0] - 173 == 0 && crsf.channel[5] > 1800){    // Only continue when throttle is 0 and arming has not failed before and prearm switch is active
                FLIGHT_STATE_SET_ARM_MODE(FLIGHT_STATE_ARMING); // Set flight state to arming (in progress)
                if(FLIGHT_STATE_PREFLIGHT_CHECK() != FLIGHT_STATE_OKAY || FLIGHT_STATE_SET_GPS_HOME() != FLIGHT_STATE_OKAY){    // when one preflight check failed or GPS home isn't set, let arming fail
                    FLIGHT_STATE_SET_ARM_MODE(FLIGHT_STATE_ARMING_FAILED);
                }
                else{
                    FLIGHT_STATE_SET_ARM_MODE(FLIGHT_STATE_ARMED);  // all checks cleared, throttle zero, ready for arm
                    FLIGHT_STATE_SET_MODE(FLIGHT_STATE_CONTROL_MODE_DIRECT_LAW);
                }
            }
            else {
                FLIGHT_STATE_SET_ARM_MODE(FLIGHT_STATE_ARMING_FAILED);  // throttle not zero or arming failed before
            }
        }
    }

    if(crsf.channel[4] < 1800){
        FLIGHT_STATE_SET_ARM_MODE(FLIGHT_STATE_DISARMED);
    }

    // motor command
    if(FLIGHT_STATE_GET_ARM_MODE() == FLIGHT_STATE_ARMED){  // Motor armed
        if(crsf.channel_raw[0] != last_throttle){
            DSHOT_SET_THROTTLE((crsf.channel_raw[0] - 173), true);
            last_throttle = crsf.channel_raw[0];
        }
    }
    else {  // Motor disarmed
        DSHOT_SET_THROTTLE(0, false);
    }



    // servo command
    if(crsf.channel[4] > 1100){
        MIXER_SET_POSITION(crsf.channel[1], crsf.channel[2], crsf.channel[3]);
    }

    // logging logic
    if(crsf.channel[4] > 1100 && logging == false){
        LOG_START();
        logging = true;
        STATUS_LED_SET_R(1000);
    }
    if(crsf.channel[4] < 1100 && logging == true){
        LOG_END();
        logging = false;
        STATUS_LED_SET_R(0);
    }

    /*if(crsf.channel[6] > 1800){
        while(1);   // REMOVE, FUCKING REMOVE BEFORE FLIGHT
    }*/

    return 0;
}