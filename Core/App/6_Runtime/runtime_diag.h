#ifndef APP_6_RUNTIME_RUNTIME_DIAG_H_
#define APP_6_RUNTIME_RUNTIME_DIAG_H_

/* Chan doan luc chay: thoi gian tac vu, rung -> telemetry Packet5. */
#include <stdint.h>
#include "6_Runtime/timebase.h"

/* Chan doan gui qua telemetry (Packet5). Gia tri max / RMS tinh tu lan doc truoc. */
typedef struct {
    uint16_t loop_max_us;     /* tac vu main loop chay lau nhat [us] */
    uint8_t  loop_max_task;   /* chi so trong scheduler_tasks[] cua tac vu do */
    uint16_t tof_read_max_us; /* doc TOF (I2C1, blocking) lau nhat [us] */
    float    gyro_vib_rms;    /* [rad/s] RMS(gyro tho - gyro da loc) roll/pitch/yaw */
    float    accel_vib_rms;   /* [m/s^2] RMS(accel tho - accel da loc) */
} SchedulerDiag_t;
/* Lay so lieu va bat dau cua so moi */
void Scheduler_DiagSnapshot(SchedulerDiag_t *out);

/* DWT cycle counter (180 MHz), dung chung voi timestamp mau IMU (timebase.h) */
static inline uint32_t Diag_Cycles(void)
{
    Timebase_Init();
    return Timebase_Cycles();
}

/* Ghi nhan tac vu main loop chay lau nhat (chi so trong scheduler_tasks[]) */
void Diag_RecordTask(uint32_t cycles, uint8_t task_index);
/* Ghi nhan lan doc ToF lau nhat */
void Diag_RecordTofRead(uint32_t cycles);
/* Rung: phan tin hieu tho ma LPF da loai (tich luy RMS) */
void Diag_AddGyroResidual(float dx, float dy, float dz);
void Diag_AddAccelResidual(float dx, float dy, float dz);

#endif /* APP_6_RUNTIME_RUNTIME_DIAG_H_ */
