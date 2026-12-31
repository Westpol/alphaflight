#include "scheduler.h"
#include "timer.h"
#include "usb.h"

#define num_tasks 100
#define num_throwaway_tasks 50
#define min_call_delta 100      // in us

struct task_stat_t{
    uint32_t average_exec_time;     // time a process takes in us
    uint32_t average_delta_time;
    uint32_t last_exec_time;
    uint32_t max_exec_time;     // max time a process takes in us (gets cleared every n seconds by special function)
    uint32_t total_exec_time;       // all execution deltas added together
    uint32_t run_count;     // gets increased every time task gets executed
    uint32_t deadline_miss_count;       // misses execution time by more than 10 us
    uint32_t max_lateness;      // absolute maximum overdue time
    uint32_t overrun_count;     // how often a task violates their max and min deltas
    uint8_t cpu_percent;
    uint32_t filter_value;      // averaging filter value [calculated: ((base delta value) * filter_value + new delta value) / filter_value + 1]
};

typedef struct{
    struct task_stat_t stat;
    task_info_t info;
    task_func_t func;
} task_t;

static struct{
    task_t task[num_tasks];
    uint32_t num_registered_tasks;
} scheduler = {0};

static struct{
    task_t task[num_throwaway_tasks];
    uint32_t task_queue[num_throwaway_tasks];
    uint32_t task_queue_index;
    uint32_t num_registered_tasks;
} throwaway_scheduler = {0};

static int32_t scheduler_add_throwaway_task(task_func_t func, uint32_t max_execution_time_us, char* task_name);
static void scheduler_execute_task(task_t* task);

#define avgr_delta_filter 10
void SCHEDULER_LOOP(void){
    while(1){
        
        // handling throwaway tasks (interrupt based tasks) once per planned task
        __disable_irq();
        if(throwaway_scheduler.task_queue_index > 0){
            task_t *throwaway_task = &throwaway_scheduler.task[throwaway_scheduler.task_queue[--throwaway_scheduler.task_queue_index]];
            __enable_irq();

            scheduler_execute_task(throwaway_task);
        }
        else {
            __enable_irq();
        }

        uint32_t now = MICROS32();

        for(uint8_t i = 0; i < scheduler.num_registered_tasks; i++){

            if((int32_t)(scheduler.task[i].info.next_execution_timestamp - now) <= 0 && scheduler.task[i].info.activated){      // if task is active and overdue
                scheduler_execute_task(&scheduler.task[i]);      // save extract task from array to own pointer (less confusion)
            }
            
        }
    }
}

static void scheduler_execute_task(task_t* task){
    uint32_t timestamp_func_start = MICROS32();
    task->info.running = true;
    uint32_t delta = task->func(&task->info);       // run task
    task->info.running = false;
    // v averaging task execution times v
    uint32_t exec_time = MICROS32() - timestamp_func_start;
    task->stat.average_exec_time = (task->stat.average_exec_time * task->stat.filter_value + exec_time) / (task->stat.filter_value + 1);
    task->stat.total_exec_time += exec_time;

    task->stat.average_delta_time = (task->stat.average_delta_time * (avgr_delta_filter - 1) + (timestamp_func_start - task->stat.last_exec_time + (avgr_delta_filter / 2))) / avgr_delta_filter;
    task->stat.last_exec_time = timestamp_func_start;

    if(!task->info.dynamic_execution_management){     // task decides next execution time (clamped) or default is being applied
        task->info.next_execution_timestamp += task->info.call_delta_norm;
    }
    else{
        delta = UTILS_MIN_UI(UTILS_MAX_UI(delta, task->info.call_delta_min), task->info.call_delta_max);      // clamp values to user min / maxes
        
        task->info.next_execution_timestamp += delta;
    }
}

int32_t SCHEDULER_DISABLE_TASK_BY_INDEX(uint32_t index){
    if(index >= scheduler.num_registered_tasks) return -1;
    if(!scheduler.task[index].info.activated){
        return 1;
    }
    scheduler.task[index].info.activated = false;
    return 0;
}

int32_t SCHEDULER_ENABLE_TASK_BY_INDEX(uint32_t index){
    if(index >= scheduler.num_registered_tasks) return -1;
    if(scheduler.task[index].info.activated){
        return 1;
    }
    scheduler.task[index].info.activated = true;
    scheduler.task[index].info.next_execution_timestamp = MICROS32();
    return 0;
}

int32_t SCHEDULER_REGISTER_TASK(task_func_t func, uint32_t delta_norm, bool dynamic_delta, uint32_t delta_min, uint32_t delta_max, uint32_t max_execution_time_us, char* task_name){

    if(scheduler.num_registered_tasks >= num_tasks) return -1;

    uint32_t task_num = scheduler.num_registered_tasks++;
    scheduler.task[task_num].info.task_index = task_num;
    scheduler.task[task_num].func = func;
    scheduler.task[task_num].info.dynamic_execution_management = dynamic_delta;
    scheduler.task[task_num].info.call_delta_min = delta_min;
    scheduler.task[task_num].info.call_delta_max = delta_max;
    scheduler.task[task_num].info.call_delta_norm = delta_norm;
    scheduler.task[task_num].info.task_name = task_name;
    scheduler.task[task_num].info.activated = true;

    return task_num;
}

static int32_t scheduler_add_throwaway_task(task_func_t func, uint32_t max_execution_time_us, char* task_name){
    for(uint32_t i = 0; i < throwaway_scheduler.num_registered_tasks; i++){
        if(throwaway_scheduler.task[i].func == func){
            throwaway_scheduler.task[i].info.max_execution_time = max_execution_time_us;
            throwaway_scheduler.task[i].info.activated = 1;
            return i;
        }
    }

    if(throwaway_scheduler.num_registered_tasks >= num_throwaway_tasks) return -1;   // check for oob exception (too many throwaway tasks)

    task_t task = {0};
    task.func = func;
    task.info.task_index = throwaway_scheduler.num_registered_tasks++;
    task.info.task_name = task_name;
    task.info.activated = 1;
    task.info.max_execution_time = max_execution_time_us;
    throwaway_scheduler.task[task.info.task_index] = task;

    return task.info.task_index;
}

int32_t SCHEDULER_REGISTER_THROWAWAY_TASK(task_func_t func, uint32_t max_execution_time_us, char* task_name){   // lifo buffer of irregular tasks (update to fifo later)
    __disable_irq();
    int32_t task_num = scheduler_add_throwaway_task(func, max_execution_time_us, task_name);
    if(task_num == -1 || throwaway_scheduler.task_queue_index >= num_throwaway_tasks){
        __enable_irq();
        return -1;
    }
    throwaway_scheduler.task_queue[throwaway_scheduler.task_queue_index++] = task_num;
    __enable_irq();
    return task_num;
}

void SCHEDULER_PRINT_TASK_PAGE_SINGLE(void){
    if(MICROS32() == 0) return; // avoid division by zero
    //USB_PRINTLN_BLOCKING("\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n");   // a few newlines
    USB_PRINTLN_BLOCKING("%-16s | %-15s | %-14s | %-10s |",
                     "Task Name",
                     "Next Execution",
                     "Exec Delta",
                     "CPU Usage");   // print header

    USB_PRINTLN_BLOCKING("------------------------------------------------------------------");  // header seperator
    float cpu_usage_total = 0;

    for(uint32_t i = 0; i < scheduler.num_registered_tasks; i++){
        //if(!scheduler.task[i].info.activated) continue;
        task_t task = scheduler.task[i];
        float cpu_usage = (float)task.stat.total_exec_time / MICROS32();
        cpu_usage_total += cpu_usage;
        USB_PRINTLN_BLOCKING("%-16s | %12lu us | %11d us | %8.2f %% |",
                     task.info.task_name,
                     task.info.next_execution_timestamp,
                     task.stat.average_exec_time,
                     cpu_usage * 100.0f);
    }

    USB_PRINTLN_BLOCKING("------------------------------------------------------------------");  // total seperator
    USB_PRINTLN_BLOCKING("%-16s | %-15s | %-14s | %8.2f %% |",
                    "Total",
                    "",
                    "",
                    cpu_usage_total * 100.0f);   // print header
}

void SCHEDULER_PRINT_THROWAWAY_TASK_PAGE_SINGLE(void){
    if(MICROS32() == 0) return; // avoid division by zero
    USB_PRINTLN_BLOCKING("%-16s | %-14s | %-10s |",
                     "Task Name",
                     "Exec Delta",
                     "CPU Usage");   // print header

    USB_PRINTLN_BLOCKING("------------------------------------------------");  // header seperator
    float cpu_usage_total = 0;

    for(uint32_t i = 0; i < throwaway_scheduler.num_registered_tasks; i++){
        //if(!scheduler.task[i].info.activated) continue;
        task_t task = throwaway_scheduler.task[i];
        float cpu_usage = (float)task.stat.total_exec_time / MICROS32();
        cpu_usage_total += cpu_usage;
        USB_PRINTLN_BLOCKING("%-16s | %11d us | %8.2f %% |",
                     task.info.task_name,
                     task.stat.average_exec_time,
                     cpu_usage * 100.0f);
    }

    USB_PRINTLN_BLOCKING("------------------------------------------------");  // header seperator
    USB_PRINTLN_BLOCKING("%-16s | %-14s | %8.2f %% |",
                    "Total",
                    "",
                    cpu_usage_total * 100.0f);   // print header
}