#include "serial_parser.h"

#include <string.h>

#include "usbd_cdc_if.h"
#include "config.h"
#include "usb.h"
#include "lsm6dso.h"
#include "gps.h"
#include "osd.h"
#include "bmp390.h"
#include "serial_passthrough.h"
#include "power_measurement.h"
#include "filesystem.h"
#include "independent_watchdog.h"
#include "flight_state.h"

static const char* commands[] = {"tasks\n", "debug\n", "save\n", "load default\n", "show gps\n", "show baro\n", "help\n", "passthrough osd\n", "passthrough gps\n", "show power\n", "blackbox status\n", "blackbox format\n", "blackbox start\n", "blackbox stop\n", "throwaway tasks\n"};
static const char* getset[] = {"get", "set"};
static const char* devices[] = {"imu", "baro", "gps", "crsf", "servo", "osd", "logger"};
//static const char* settings[][7] = {{"rate"}, {"rate", "offset"}, {"rate", "protocol"}, {"channel throttle", "channel pitch", "channel roll", "telemetry"}, {"aileron left", "aileron right", "pitch", "min", "max", "center", "direction"}, {"enable"}, {"rate", "log data"}};

static SERIAL_PARSER_RETURN_TYPE print_help();

static uint8_t parser_call_count = 0;

SERIAL_PARSER_RETURN_TYPE SERIAL_PARSER_PARSE(uint8_t* buffer, uint32_t len){
    parser_call_count++;

    //-------------------- check for fixed commands -------------------------
    int16_t command_type = -1;
    for(uint16_t i = 0; i < sizeof(commands) / sizeof(commands[0]); i++){
        if(len == strlen(commands[i]) && strncmp((const char*)buffer, commands[i], UTILS_MIN_I(strlen(commands[i]), len)) == 0){    // strlen(commands[i]) - 1 to cut off \n in order to successfully parse get/set command
            command_type = i;
            break;
        }
    }

    switch (command_type) {
        case 0:
            SCHEDULER_PRINT_TASK_PAGE_SINGLE();
        break;

        case 1:
            USB_STATUS(NULL);
        break;

        case 2:
            if(CONFIG_STORE_TO_SD() == CONFIG_OKAY){
                USB_PRINTLN("Successfully saved config to SD card!");
            } else{
                USB_PRINTLN("Save failed! Retry or else all changes will be lost upon reboot!");
            }
        break;

        case 3:
            if(CONFIG_LOAD_DEFAULTS() == CONFIG_OKAY){
                USB_PRINTLN("Successfully loaded defaults. Changes not persistent, use 'save' to keep changes!");
            } else{
                USB_PRINTLN("Loading defaults failed!");
            }
        break;

        case 4:
            GPS_PRINT_DATA();
        break;

        case 5:
            BARO_PRINT_DATA();
        break;

        case 6:
            print_help();
        break;

        case 7:
            if(FLIGHT_STATE_GET_ARM_MODE() != FLIGHT_STATE_DISARMED) return SERIAL_PARSER_FAIL;
            IWDG_DISABLE();
            PASSTHROUGH_START(OSD_GET_UART());
            IWDG_ENABLE();
        break;

        case 8:
            if(FLIGHT_STATE_GET_ARM_MODE() != FLIGHT_STATE_DISARMED) return SERIAL_PARSER_FAIL;
            IWDG_DISABLE();
            PASSTHROUGH_START(GPS_GET_UART());
            IWDG_ENABLE();
        break;

        case 9:
            POWER_MEASUREMENT_PRINT_DATA();
        break;

        case 10:
            USB_PRINTLN("Flight number: %d\n", FS_GET_LATEST_FN());
        break;

        case 11:
            fs_reset_superblock();
            FS_LOAD_SUPERBLOCK();
            USB_PRINTLN("Superblock reset!\n");
        break;

        case 12:
            if(LOG_START() == LOG_OKAY){
                USB_PRINTLN("Log started.\n");
            } else{
                USB_PRINTLN("Error while starting log!\n");
            }
        break;

        case 13:
            if(LOG_END() == LOG_OKAY){
                USB_PRINTLN("Log stopped.\n");
            } else{
                USB_PRINTLN("Error while stopping log!\n");
            }
        break;

        case 14:
            SCHEDULER_PRINT_THROWAWAY_TASK_PAGE_SINGLE();
        break;
    }

    if(command_type != -1){     // command was of fixed type, return here
        return SERIAL_PARSER_OKAY;
    }

    //------------------------- get/set ----------------------------------
    int16_t getset_type = -1;
    for(uint16_t i = 0; i < sizeof(getset) / sizeof(getset[0]); i++){
        if(len == strlen(getset[i]) && strncmp((const char*)buffer, getset[i], UTILS_MIN_I(strlen(getset[i]), len)) == 0){    // strlen(commands[i]) - 1 to cut off \n in order to successfully parse get/set command
            getset_type = i;
            break;
        }
    }

    if(getset_type == -1){  // either fixed command or get/set after this point
        USB_PRINTLN("Command not found!");
        return SERIAL_PARSER_FAIL;
    }

    //------------------------ devices ------------------------------------
    int16_t device_type = -1;
    for(uint16_t i = 0; i < sizeof(getset) / sizeof(getset[0]); i++){
        if(len == strlen(devices[i]) && strncmp((const char*)&buffer[4], devices[i], UTILS_MIN_I(strlen(devices[i]), len)) == 0){    // strlen(commands[i]) - 1 to cut off \n in order to successfully parse get/set command
            device_type = i;
            break;
        }
    }

    if(device_type == -1){  // completely acceptable message after this point
        USB_PRINTLN("Command not found!");
        return SERIAL_PARSER_FAIL;
    }

    // message processing
    switch(device_type){
        case 0:
            if(getset_type == 1){

            } else{
                IMU_PRINT_CONFIG();
            }
        break;

        case 1:

        break;

        case 2:

        break;

        case 3:

        break;

        case 4:

        break;

        case 5:

        break;

        case 6:

        break;

        default:
            // achievement unlocked: How did we get here?
        break;
    }

    USB_PRINTLN("Command not found!");
    return SERIAL_PARSER_OKAY;
}

static SERIAL_PARSER_RETURN_TYPE print_help(){
    USB_PRINTLN("help page\n\n"
        "List of hard commands:\n"
        "help\t\t\tprints help page\n"
        "tasks\t\t\tprints all tasks and their respective CPU load\n"
        "throwaway tasks\t\tprints all throwaway tasks ever registered and their respective CPU load\n"
        "debug\t\t\tprints debug value(s) set by user\n"
        "show [device]\t\tprints device data, devices available: [gps, baro, power]\n"
        "load default\t\tloads default config values in non permanent storage\n"
        "save\t\t\tsaves config data to the SD card\n"
        "passthrough \t\tsets up a uart to usb passthrough [gps, osd] (need to restart FC to deactivate)\n"
        "blackbox status \toutputs current flight number for the next flight\n"
        "blackbox format \tformats blackbox flights on SD card\n"
        "blackbox start \t\tstarts blackbox flight log\n"
        "blackbox stop \t\tstops blackbox flight log\n");

    return SERIAL_PARSER_OKAY;
}