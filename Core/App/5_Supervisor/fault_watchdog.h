#ifndef APP_5_SUPERVISOR_FAULT_WATCHDOG_H_
#define APP_5_SUPERVISOR_FAULT_WATCHDOG_H_

/* Phat hien loi cam bien IMU -> khoi phuc bus / tat motor. */
#include "6_Runtime/task_table.h"

/* Goi MOI vong main loop: phat hien mau gyro ngung (DMA I2C ket) ->
 * khoi phuc bus, qua IMU_STALL_CUT_MS thi tat motor + SAFETY. */
void Scheduler_ImuWatchdog(SchedulerContext_t *ctx);
/* So lan watchdog IMU da tat motor tu luc boot (Live Expressions) */
extern volatile uint32_t g_imu_stall_cut_count;

#endif /* APP_5_SUPERVISOR_FAULT_WATCHDOG_H_ */
