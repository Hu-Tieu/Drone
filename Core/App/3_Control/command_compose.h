#ifndef APP_3_CONTROL_COMMAND_COMPOSE_H_
#define APP_3_CONTROL_COMMAND_COMPOSE_H_

#include "flight_types.h"

#define TORQUE_FF_MAX_NM            0.3f
#define TORQUE_FF_THRUST_RATIO_MAX  1.5f
uint8_t Controller_SetTorqueFF(float tau_x, float tau_y);
void Controller_ComputeTorqueTotal(ControlSystem_t *sys, float thrust);

float Control_TiltCompensatedThrust(const ControlSystem_t *sys);

#endif
