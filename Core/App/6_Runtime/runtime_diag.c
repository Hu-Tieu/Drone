/* ============================================================
 *        runtime_diag.c - chan doan thoi gian / rung
 * ============================================================ */
#include "6_Runtime/runtime_diag.h"
#include "main.h"
#include <math.h>

/* ============================================================
 * Chan doan (telemetry Packet5, xem Scheduler_DiagSnapshot)
 * ============================================================ */
static uint32_t diag_loop_max_cyc = 0U;
static uint8_t  diag_loop_max_task = 0U;
static uint32_t diag_tof_max_cyc = 0U;
static float    diag_gyro_sq = 0.0f;
static uint32_t diag_gyro_n = 0U;
static float    diag_accel_sq = 0.0f;
static uint32_t diag_accel_n = 0U;

void Diag_RecordTask(uint32_t cycles, uint8_t task_index)
{
    if (cycles > diag_loop_max_cyc)
    {
        diag_loop_max_cyc = cycles;
        diag_loop_max_task = task_index;
    }
}

void Diag_RecordTofRead(uint32_t cycles)
{
    if (cycles > diag_tof_max_cyc)
        diag_tof_max_cyc = cycles;
}

void Diag_AddGyroResidual(float dx, float dy, float dz)
{
    diag_gyro_sq += dx * dx + dy * dy + dz * dz;
    diag_gyro_n++;
}

void Diag_AddAccelResidual(float dx, float dy, float dz)
{
    diag_accel_sq += dx * dx + dy * dy + dz * dz;
    diag_accel_n++;
}

/* ============================================================
 *               Chan doan (telemetry Packet5)
 * ============================================================ */
static uint16_t diag_cyc_to_us(uint32_t cyc)
{
    const uint32_t us = cyc / (SystemCoreClock / 1000000U);
    return (uint16_t)((us > 65535U) ? 65535U : us);
}

void Scheduler_DiagSnapshot(SchedulerDiag_t *out)
{
    out->loop_max_us = diag_cyc_to_us(diag_loop_max_cyc);
    out->loop_max_task = diag_loop_max_task;
    out->tof_read_max_us = diag_cyc_to_us(diag_tof_max_cyc);
    out->gyro_vib_rms = (diag_gyro_n > 0U) ? sqrtf(diag_gyro_sq / (float)diag_gyro_n) : 0.0f;
    out->accel_vib_rms = (diag_accel_n > 0U) ? sqrtf(diag_accel_sq / (float)diag_accel_n) : 0.0f;

    diag_loop_max_cyc = 0U;
    diag_tof_max_cyc = 0U;
    diag_gyro_sq = 0.0f;
    diag_gyro_n = 0U;
    diag_accel_sq = 0.0f;
    diag_accel_n = 0U;
}
