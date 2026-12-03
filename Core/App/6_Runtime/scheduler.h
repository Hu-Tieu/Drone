#ifndef CONTROLLER_SCHEDULER_H
#define CONTROLLER_SCHEDULER_H

#include "stdint.h"

/* ============================================================
 *                     SYSTEM BASE TIMING
 * ============================================================ */
#define SCHEDULER_BASE_HZ      1600U

/* ============================================================
 *                     CONTROL LOOP RATES
 * ============================================================ */
#define GYRO_UPDATE_HZ          800U
#define ACCEL_UPDATE_HZ         200U
#define BARO_UPDATE_HZ          50U
#define MAG_UPDATE_HZ           25U
#define RATE_LOOP_HZ            400U
#define ANGLE_LOOP_HZ           200U
#define VELOCITY_LOOP_HZ        100U
#define POSITION_LOOP_HZ        25U
#define LOWER_LOOP_HZ            10U

/* ============================================================
 *                  AUTO DIVIDER CALCULATION
 * ============================================================ */
#define DIV_GYRO_UPDATE          (SCHEDULER_BASE_HZ / GYRO_UPDATE_HZ)
#define DIV_LOWER_LOOP           (SCHEDULER_BASE_HZ / LOWER_LOOP_HZ)
/* ============================================================
 *                        SYSTEM FLAGS
 * ============================================================ */
typedef uint32_t system_flag_t;

#define FLAG_LOWER_LOOP         (1U << 4)
#define FLAG_GPS                (1U << 5)
#define FLAG_RF24_IRQ           (1U << 7)
#define FLAG_VL53CX_IRQ         (1U << 8)
#define FLAG_VBAT_HALF_UPDATE   (1U << 9)
#define FLAG_VBAT_FULL_UPDATE   (1U << 10)
#define FLAG_GYRO_UPDATE        (1U << 11)
#define FLAG_RECEIVER_IBUS      (1U << 12)

#define FLAG_SENSOR_RESET       (1U << 14)
#define FLAG_INS                (1U << 15)
typedef struct
{
    system_flag_t system;
} flag_t;

extern volatile flag_t g_flag;

extern volatile uint32_t g_phase_lower_us;

void Scheduler_SetFlagFromISR(system_flag_t flag);

/* ============================================================
 * Theo doi reset (bao len PC qua Packet1.status_flags, rf24.h)
 * ============================================================ */
typedef enum {
    RESET_SOURCE_BOOT   = 0U,
    RESET_SOURCE_BUTTON = 1U,
    RESET_SOURCE_PC     = 2U,
} ResetSource_t;

typedef enum {
    BOOT_REASON_POWER    = 0U,
    BOOT_REASON_NRST     = 1U,
    BOOT_REASON_SOFTWARE = 2U,
    BOOT_REASON_WATCHDOG = 3U,
} BootReason_t;

void Scheduler_RequestSensorReset(ResetSource_t source);
void Scheduler_CommitSensorReset(void);
void Scheduler_CaptureBootReason(void);
uint16_t Scheduler_ResetStatusBits(void);

#endif