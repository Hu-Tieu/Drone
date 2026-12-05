#ifndef DRIVERS_SENSOR_TOF_H_
#define DRIVERS_SENSOR_TOF_H_

#include <stdint.h>
#include "5_Supervisor/fault_report.h"
#define TIMING_BUDGET           (50U)

extern long tof_last_distance_mm;
extern volatile uint16_t tof_sample_sequence;

#define TOF_STALL_TIMEOUT_MS    (TIMING_BUDGET * 6U)
#define TOF_RETRY_MAX_FLIGHT    5U

/* ==== READ RATE: FAST / SLOW PROBE / OFF ==== */
#define TOF_SLOW_AFTER_MS       2000U
#define TOF_SLOW_PERIOD_MS      1000U
#define TOF_MODE_FAST           0U
#define TOF_MODE_SLOW           1U
#define TOF_MODE_OFF            2U

typedef struct
{
    uint16_t sigma_x10;
    uint16_t signal_x10;
    uint16_t ambient_x100;
    uint8_t  status;
    uint8_t  n_targets;
} TofQuality_t;

#define TOF_STATUS_NO_TARGET    255U
#define TOF_GATE_SIG_MM         10.0f
#define TOF_GATE_SIG_REL        0.03f
#define TOF_GATE_SIGNAL_D2      1.5f

DrvStatus_t TOF_Init(void);
DrvStatus_t TOF_Reinitialize(void);
DrvStatus_t TOF_Watchdog(uint32_t now_ms, uint8_t on_ground);
DrvStatus_t TOF_Read(long *distance, uint8_t *valid);
void TOF_GetQuality(TofQuality_t *q);
void TOF_SetEnabled(uint8_t on);
uint8_t TOF_Mode(void);

#endif
