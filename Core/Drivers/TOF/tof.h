#ifndef DRIVERS_SENSOR_TOF_H_
#define DRIVERS_SENSOR_TOF_H_

#include <stdint.h>
#define TIMING_BUDGET           (200U)

extern long tof_last_distance_mm;
/* Bits 0-13 count ranging events; bit 14 marks ToF reinitialization; bit 15 is validity. */
extern volatile uint16_t tof_sample_sequence;
extern volatile uint8_t tof_enabled;

int32_t TOF_Init(void);
int32_t TOF_Reinitialize(void);
uint8_t TOF_distance(long *distance);

#endif /* DRIVERS_SENSOR_TOF_H_ */
