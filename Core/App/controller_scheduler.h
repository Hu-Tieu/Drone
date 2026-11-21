#ifndef CONTROLLER_SCHEDULER_H
#define CONTROLLER_SCHEDULER_H

#include "stdint.h"

/* ============================================================
 *                  SYSTEM BASE TIMING
 * ============================================================ */
#define SCHEDULER_BASE_HZ      1600U      // TIM6 = 1.6kHz master tick


/* ============================================================
 *                  CONTROL LOOP RATES
 *      (Chỉ chỉnh tần số ở đây)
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
#define TOF_POLL_HZ              20U

/* ---------------- Cat canh / ground state / tilt ----------------
 * Gia tri MAC DINH luc khoi dong. Chinh online tu PC (realtime_data.py, goi
 * RX_RESET_SENSORS_ID + RX_FLIGHT_TUNING_MAGIC) -> FlightTuning_t. */
/* Bat PID khi thrust_sp >= ratio * m * g. Thap hon de vong goc giu drone
 * thang ngay tu luc motor moi quay (truoc la 0.5). */
#define PID_ENABLE_THRUST_RATIO     0.3f
/* Duoi nguong nay coi nhu drone con cham dat -> khoa thanh phan I
 * (chan ti dat chan chuyen dong -> I tich luy sai, nhac len bi giat). */
#define LANDED_THRUST_RATIO         0.85f
/* Phai vuot LANDED_THRUST_RATIO lien tuc bay lau moi coi la da cat canh */
#define AIRBORNE_CONFIRM_MS         300U
/* Da bay: chi coi la cham dat lai khi thrust < nguong nay (tre/hysteresis),
 * de ha do cao (thrust < hover) khong xoa I giua khong trung */
#define GROUND_RETURN_THRUST_RATIO  0.5f
/* Bu luc day khi nghieng: T = thrust_sp / (cos(roll) cos(pitch)), toi da
 * TILT_COMP_MAX lan (1/cos(35 deg) ~ 1.22) de khong vot khi drone lat */
#define TILT_COMP_MAX               1.22f
/* Goc nghieng toi da khi gat het can roll/pitch (truoc la 45 deg) */
#define MAX_TILT_ANGLE_DEG          25.0f
/* ============================================================
 *                  AUTO DIVIDER CALCULATION
 * ============================================================ */
#define DIV_GYRO_UPDATE          (SCHEDULER_BASE_HZ / GYRO_UPDATE_HZ)
#define DIV_ACCEL_UPDATE         (SCHEDULER_BASE_HZ / ACCEL_UPDATE_HZ)
#define DIV_MAG_UPDATE           (SCHEDULER_BASE_HZ / MAG_UPDATE_HZ)
#define DIV_BARO_UPDATE          (SCHEDULER_BASE_HZ / BARO_UPDATE_HZ)
#define DIV_RATE_LOOP            (SCHEDULER_BASE_HZ / RATE_LOOP_HZ)
#define DIV_ANGLE_LOOP           (SCHEDULER_BASE_HZ / ANGLE_LOOP_HZ)
#define DIV_VELOCITY_LOOP        (SCHEDULER_BASE_HZ / VELOCITY_LOOP_HZ)
#define DIV_POSITION_LOOP        (SCHEDULER_BASE_HZ / POSITION_LOOP_HZ)
#define DIV_LOWER_LOOP           (SCHEDULER_BASE_HZ / LOWER_LOOP_HZ)
#define DIV_TOF_POLL             (SCHEDULER_BASE_HZ / TOF_POLL_HZ)
/* ============================================================
 *                  SYSTEM FLAGS
 * ============================================================ */
typedef uint32_t system_flag_t;

#define FLAG_RATE_LOOP          (1U << 0)
#define FLAG_ANGLE_LOOP         (1U << 1)
#define FLAG_VELOCITY_LOOP      (1U << 2)
#define FLAG_POSITION_LOOP      (1U << 3)
#define FLAG_LOWER_LOOP         (1U << 4)
#define FLAG_RPM_HALF           (1U << 5)
#define FLAG_RPM_FULL           (1U << 6)  
#define FLAG_RF24_IRQ           (1U << 7)
#define FLAG_VL53CX_IRQ         (1U << 8)
#define FLAG_VBAT_HALF_UPDATE   (1U << 9)
#define FLAG_VBAT_FULL_UPDATE   (1U << 10)
#define FLAG_GYRO_UPDATE        (1U << 11)
/* Receiver IBUS DMA complete flag */
#define FLAG_RECEIVER_IBUS      (1U << 12)
/* Request a new gyro DMA frame (gyro + optional accel/mag). */
#define FLAG_GYRO_READ_REQ      (1U << 13)
/* Request a sensor/controller reset from the user button. */
#define FLAG_SENSOR_RESET       (1U << 14)
typedef struct
{
    system_flag_t system;
} flag_t;


extern volatile flag_t g_flag;

/* Runtime phase-shift configuration (microseconds) for non-rate loops.
 * Effective resolution is one scheduler tick: 1e6 / SCHEDULER_BASE_HZ (625us at 1600Hz).
 */
extern volatile uint32_t g_phase_angle_us;
extern volatile uint32_t g_phase_velocity_us;
extern volatile uint32_t g_phase_position_us;
extern volatile uint32_t g_phase_lower_us;

/* Return one ready flag with highest priority. Returns 0 when no task is ready. */
/* Scheduler_SelectHighestPriority removed (unused) */

/* Set a scheduler flag from ISR/callback context. */
void Scheduler_SetFlagFromISR(system_flag_t flag);

/* ---- Theo doi reset (bao len PC qua Packet1.status_flags, rf24.h) ---- */
typedef enum {
    RESET_SOURCE_BOOT   = 0U,   /* chua co reset sensor nao tu luc boot */
    RESET_SOURCE_BUTTON = 1U,   /* USER button tren drone */
    RESET_SOURCE_PC     = 2U,   /* lenh RESET ALL tu PC */
} ResetSource_t;

typedef enum {
    BOOT_REASON_POWER    = 0U,  /* cap nguon / brown-out */
    BOOT_REASON_NRST     = 1U,  /* nut RESET (chan NRST) / ST-Link */
    BOOT_REASON_SOFTWARE = 2U,  /* NVIC_SystemReset */
    BOOT_REASON_WATCHDOG = 3U,  /* IWDG / WWDG / low-power */
} BootReason_t;

/* Yeu cau reset sensor (dat FLAG_SENSOR_RESET), ghi nho nguon */
void Scheduler_RequestSensorReset(ResetSource_t source);
/* Goi trong reset_sensor_and_control_state(): tang bo dem, chot nguon */
void Scheduler_CommitSensorReset(void);
/* Doc + xoa co reset RCC, goi 1 lan som trong main() */
void Scheduler_CaptureBootReason(void);
/* Cac bit reset cho status_flags (TELEM_STATUS_RESET_* trong rf24.h) */
uint16_t Scheduler_ResetStatusBits(void);


#endif