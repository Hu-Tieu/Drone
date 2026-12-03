#ifndef APP_5_SUPERVISOR_FLIGHT_MODE_H_
#define APP_5_SUPERVISOR_FLIGHT_MODE_H_

#include "flight_types.h"
#include "5_Supervisor/system_mode.h"

SystemMode_t FlightMode_Get(void);
const ModeConfig_t *FlightMode_GetConfig(void);
void FlightMode_ForceSafety(uint8_t allow_rearm);
uint8_t FlightMode_RearmPending(void);
void FlightMode_HandleRequest(ControlSystem_t *sys, SystemMode_t requested_mode);
uint8_t FlightMode_PidEnabled(const ControlSystem_t *sys);

#endif
