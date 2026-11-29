#ifndef DRIVERS_SENSOR_TOF_H_
#define DRIVERS_SENSOR_TOF_H_

#include <stdint.h>
#define TIMING_BUDGET           (50U)

extern long tof_last_distance_mm;
extern volatile uint16_t tof_sample_sequence;

#define TOF_STALL_TIMEOUT_MS    (TIMING_BUDGET * 6U)
extern volatile uint16_t tof_recover_count;

int32_t TOF_Init(void);
int32_t TOF_Reinitialize(void);
uint8_t TOF_Watchdog(uint32_t now_ms, uint8_t allow_full_reinit);
#define TOF_PENDING             (2U)
uint8_t TOF_distance(long *distance);

#endif
