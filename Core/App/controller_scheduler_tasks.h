#ifndef CONTROLLER_SCHEDULER_TASKS_H
#define CONTROLLER_SCHEDULER_TASKS_H

#include <stdint.h>
#include "system_mode.h"
#ifdef __cplusplus
extern "C" {
#endif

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

/* 1 = drone coi nhu con tren dat (thrust thap / chua xac nhan cat canh),
 * thanh phan I cua vong rate/angle dang bi khoa */
uint8_t Scheduler_IsOnGround(void);
/* 1 = pin < VBAT_ARM_MIN (co tre), dang cam ARM. Mac dinh 1 khi chua do xong. */
uint8_t Scheduler_IsVbatLow(void);
/* Mode hien tai (SAFETY/TEST/IDLE/FLIGHT...) */
SystemMode_t Scheduler_GetMode(void);

/* Tham so cat canh / bu nghieng, chinh online tu PC. Giu qua reset sensor,
 * ve gia tri mac dinh (controller_scheduler.h) khi tat nguon. */
typedef struct {
    float    pid_enable_ratio;      /* * m*g */
    float    landed_ratio;          /* * m*g */
    float    ground_return_ratio;   /* * m*g */
    uint16_t airborne_confirm_ms;
    float    tilt_comp_max;         /* >= 1, 1 = tat bu nghieng */
    float    max_tilt_rad;          /* goc nghieng khi gat het can */
} FlightTuning_t;

const FlightTuning_t *Scheduler_GetFlightTuning(void);
/* So lan dt giua 2 mau gyro > 1.5 chu ky (mat / tre mau), mod 256 -> Packet1 */
uint8_t Scheduler_GetImuGapCount(void);
/* Kep vao khoang an toan roi ap dung. Tra ve 1 neu hop le. */
uint8_t Scheduler_SetFlightTuning(const FlightTuning_t *tuning);
/* 1 = da nhan tham so tu PC tu luc khoi dong */
uint8_t Scheduler_FlightTuningReceived(void);

// Main entry to run all tasks for set flags
void Scheduler_RunTasks(uint32_t *pending_flags, SchedulerContext_t *ctx);
void Scheduler_ForceSafetyMode(uint8_t allow_rearm);
/* Goi tu ngat TIM6 (GYRO_UPDATE_HZ): phat lenh doc IMU bang DMA */
void Scheduler_GyroReadFromISR(void);
/* Goi MOI vong main loop: phat hien mau gyro ngung (DMA I2C ket) ->
 * khoi phuc bus, qua IMU_STALL_CUT_MS thi tat motor + SAFETY. */
void Scheduler_ImuWatchdog(SchedulerContext_t *ctx);
/* So lan watchdog IMU da tat motor tu luc boot (Live Expressions) */
extern volatile uint32_t g_imu_stall_cut_count;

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

#ifdef __cplusplus
}
#endif

#endif // CONTROLLER_SCHEDULER_TASKS_H
