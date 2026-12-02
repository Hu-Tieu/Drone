#ifndef DRIVERS_SENSOR_TOF_H_
#define DRIVERS_SENSOR_TOF_H_

#include <stdint.h>
#include "5_Supervisor/fault_report.h"
#define TIMING_BUDGET           (50U)

extern long tof_last_distance_mm;
extern volatile uint16_t tof_sample_sequence;

#define TOF_STALL_TIMEOUT_MS    (TIMING_BUDGET * 6U)
#define TOF_RETRY_MAX_FLIGHT    5U

DrvStatus_t TOF_Init(void);
DrvStatus_t TOF_Reinitialize(void);
DrvStatus_t TOF_Watchdog(uint32_t now_ms, uint8_t on_ground);
DrvStatus_t TOF_Read(long *distance, uint8_t *valid);

#endif
