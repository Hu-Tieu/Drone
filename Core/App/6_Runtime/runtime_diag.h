#ifndef APP_6_RUNTIME_RUNTIME_DIAG_H_
#define APP_6_RUNTIME_RUNTIME_DIAG_H_

#include <stdint.h>
#include "6_Runtime/timebase.h"

typedef struct {
    uint16_t loop_max_us;
    uint8_t  loop_max_task;
    uint16_t tof_read_max_us;
    float    gyro_vib_rms;
    float    accel_vib_rms;
} SchedulerDiag_t;
void Scheduler_DiagSnapshot(SchedulerDiag_t *out);

static inline uint32_t Diag_Cycles(void)
{
    Timebase_Init();
    return Timebase_Cycles();
}

void Diag_RecordTask(uint32_t cycles, uint8_t task_index);
void Diag_RecordTofRead(uint32_t cycles);
void Diag_AddGyroResidual(float dx, float dy, float dz);
void Diag_AddAccelResidual(float dx, float dy, float dz);

#endif
