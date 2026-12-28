#ifndef EMERGENCY_MODE_H
#define EMERGENCY_MODE_H

#include "common.h"

#include "scheduler.h"
#include "independent_watchdog.h"
#include "status_led.h"
#include "servo.h"
#include "spi.h"
#include "stm32h7xx_ll_gpio.h"
#include "lsm6dso.h"
#include "bmp390.h"
#include "mmc5983ma.h"
#include "dshot.h"
#include "crossfire.h"
#include "gps.h"
#include "osd.h"
#include "power_measurement.h"
#include "flight_control.h"
#include "flight_state.h"

#define EMERGENCY_MODE_DATA_MAGIC 0x7AC6B92F
#define EMERGENCY_MODE_VALID_SNAPSHOT 0xF2C92DA4
#define EMERGENCY_MODE_INVALID_SNAPSHOT 0x0D36D25B

typedef struct{
    uint32_t magic;
    uint32_t valid_snapshot;
    servo_config_t servo_config;
    dshot_config_t dshot_config;
    FLIGHT_STATE_GPS_HOME_POINT gps_home_point;
    uint32_t crc;
} EMERGENCY_MODE_NOINIT_DATA;
_Static_assert(sizeof(EMERGENCY_MODE_NOINIT_DATA) % 4 == 0, "Structure size must be divisible by 4");

void EMERGENCY_MODE_NORMAL_BOOT_INIT(void);
void EMERGENCY_MODE_TAKE_DATA_SNAPSHOT(void);
void EMERGENCY_MODE_SET_GPS_HOME(GPS_PROCESSED_T);
void EMERGENCY_MODE_RUN(void);

#endif