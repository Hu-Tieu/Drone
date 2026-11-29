#ifndef APP_2_GUIDANCE_SETPOINT_GENERATOR_H_
#define APP_2_GUIDANCE_SETPOINT_GENERATOR_H_

#include "flight_types.h"
#include "5_Supervisor/system_mode.h"

void Setpoint_FromReceiver(DroneSensor_t *sensor, ControlSignals_t *signals, SystemMode_t mode);

#endif
