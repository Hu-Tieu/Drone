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
/* Kep vao khoang an toan roi ap dung. Tra ve 1 neu hop le. */
uint8_t Scheduler_SetFlightTuning(const FlightTuning_t *tuning);
/* 1 = da nhan tham so tu PC tu luc khoi dong */
uint8_t Scheduler_FlightTuningReceived(void);

// Main entry to run all tasks for set flags
void Scheduler_RunTasks(uint32_t *pending_flags, SchedulerContext_t *ctx);
void Scheduler_ForceSafetyMode(uint8_t allow_rearm);

#ifdef __cplusplus
}
#endif

#endif // CONTROLLER_SCHEDULER_TASKS_H
