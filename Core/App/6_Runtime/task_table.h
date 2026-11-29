#ifndef APP_6_RUNTIME_TASK_TABLE_H_
#define APP_6_RUNTIME_TASK_TABLE_H_

/* Bang tac vu: co (flag) -> ham xu ly. */
#include <stdint.h>
#include "5_Supervisor/system_mode.h"

/* Forward declare ControlSystem_t to avoid circular includes. */
struct ControlSystem_t;


/* SystemMode_t and ModeConfig_t are declared in system_mode.h */
// Execution context passed to every scheduler task handler.
typedef struct {
    void *sys; /* opaque pointer to ControlSystem_t; cast in .c */
} SchedulerContext_t;

// Handler function type (single context pointer).
typedef void (*SchedulerTaskHandler_t)(SchedulerContext_t *ctx);

typedef struct {
    uint32_t flag;
    SchedulerTaskHandler_t handler;
} SchedulerTask_t;

// Expose the task table and count
extern const SchedulerTask_t scheduler_tasks[];
extern const int num_scheduler_tasks;

/* So lan dt giua 2 mau gyro > 1.5 chu ky (mat / tre mau), mod 256 -> Packet1 */
uint8_t Scheduler_GetImuGapCount(void);
// Main entry to run all tasks for set flags
void Scheduler_RunTasks(uint32_t *pending_flags, SchedulerContext_t *ctx);
/* Goi tu ngat TIM6 (GYRO_UPDATE_HZ): phat lenh doc IMU bang DMA */
void Scheduler_GyroReadFromISR(void);
/* Ve 0 bo dem pipeline (goi tu Scheduler_ForceSafetyMode) */
void TaskTable_ResetPipeline(void);

#endif /* APP_6_RUNTIME_TASK_TABLE_H_ */
