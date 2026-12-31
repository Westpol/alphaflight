
#include "common.h"

#ifndef SCHEDULER_H_
#define SCHEDULER_H_

typedef enum{
    SCHEDULER_OKAY,
    SCHEDULER_REGISTERING_MAX_TASKS_REACHED,
    SCHEDULER_TIMER_PROBLEM

} SCHEDULER_RETURN_TYPE;

typedef struct{
    uint32_t next_execution_timestamp;
    
    uint32_t call_delta_max;        // given while registering task
    uint32_t call_delta_min;
    uint32_t call_delta_norm;
    uint32_t max_execution_time;    // after time delta gets exceeded, the function must return

    volatile bool dynamic_execution_management;     // given while registering task, can be changed by wwdg, activates using task given deltas

    volatile bool running;      // for wwdg function, true while task executes
    volatile bool activated;        // activate / deactivate task
    uint32_t task_index;
    char* task_name;
} task_info_t;

typedef uint32_t (*task_func_t)(const task_info_t *task);

int32_t SCHEDULER_REGISTER_TASK(task_func_t func, uint32_t delta_norm, bool dynamic_delta, uint32_t delta_min, uint32_t delta_max, uint32_t max_execution_time_us, char* task_name);
void SCHEDULER_LOOP(void);

int32_t SCHEDULER_REGISTER_THROWAWAY_TASK(task_func_t func, uint32_t max_execution_time_us, char* task_name);

int32_t SCHEDULER_DISABLE_TASK_BY_INDEX(uint32_t index);
int32_t SCHEDULER_ENABLE_TASK_BY_INDEX(uint32_t index);

void SCHEDULER_PRINT_TASK_PAGE_SINGLE(void);
void SCHEDULER_PRINT_THROWAWAY_TASK_PAGE_SINGLE(void);

#endif