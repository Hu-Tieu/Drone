#ifndef APP_5_SUPERVISOR_FAULT_WATCHDOG_H_
#define APP_5_SUPERVISOR_FAULT_WATCHDOG_H_

#include "6_Runtime/task_table.h"

void Scheduler_ImuWatchdog(SchedulerContext_t *ctx);
extern volatile uint32_t g_imu_stall_cut_count;

#endif
