#ifndef DRIVERS_SENSOR_TOF_H_
#define DRIVERS_SENSOR_TOF_H_

#include <stdint.h>
/* 50 ms = 20 Hz. 200 ms cu chi 5 Hz va moi mau la trung binh 200 ms -> estimator
 * do cao bi giat 5 Hz (thrust rang cua) va TOF cham khi drone len / xuong. */
#define TIMING_BUDGET           (50U)

extern long tof_last_distance_mm;
/* Bits 0-13 count ranging events; bit 14 marks ToF reinitialization; bit 15 is validity. */
extern volatile uint16_t tof_sample_sequence;
extern volatile uint8_t tof_enabled;

int32_t TOF_Init(void);
int32_t TOF_Reinitialize(void);
uint8_t TOF_distance(long *distance);

#endif /* DRIVERS_SENSOR_TOF_H_ */
