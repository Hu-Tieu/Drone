#ifndef APP_6_RUNTIME_TASK_TABLE_H_
#define APP_6_RUNTIME_TASK_TABLE_H_

#include <stdint.h>
#include "5_Supervisor/system_mode.h"

struct ControlSystem_t;

typedef struct {
    void *sys;
} SchedulerContext_t;

typedef void (*SchedulerTaskHandler_t)(SchedulerContext_t *ctx);

typedef struct {
    uint32_t flag;
    SchedulerTaskHandler_t handler;
} SchedulerTask_t;

extern const SchedulerTask_t scheduler_tasks[];
extern const int num_scheduler_tasks;

uint32_t Scheduler_GetImuGapCount(void);
void Scheduler_RunTasks(uint32_t *pending_flags, SchedulerContext_t *ctx);
void Scheduler_GyroReadFromISR(void);
void TaskTable_ResetPipeline(void);

#endif
