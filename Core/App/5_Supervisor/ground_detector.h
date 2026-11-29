#ifndef APP_5_SUPERVISOR_GROUND_DETECTOR_H_
#define APP_5_SUPERVISOR_GROUND_DETECTOR_H_

#include "flight_types.h"

uint8_t GroundDetector_IsOnGround(void);
void GroundDetector_Update(const ControlSystem_t *sys, uint8_t pid_active);
void GroundDetector_FreezeIntegrators(ControlSystem_t *sys);

#endif
