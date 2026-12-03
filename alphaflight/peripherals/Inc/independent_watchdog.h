#ifndef INDEPENDENT_WATCHDOG_H
#define INDEPENDENT_WATCHDOG_H

#include "common.h"
#include "scheduler.h"

uint32_t IWDG_RESET_COUNTER(const task_info_t* info);
void IWDG_DISABLE(void);
void IWDG_ENABLE(void);
void IWDG_RESET_COUNTER_INTERRUPT(void);

#endif