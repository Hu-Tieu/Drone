#ifndef APP_2_GUIDANCE_SETPOINT_GENERATOR_H_
#define APP_2_GUIDANCE_SETPOINT_GENERATOR_H_

/* Tao diem dat: drone can di dau? */
#include "flight_types.h"
#include "5_Supervisor/system_mode.h"

/* Can tay cam (iBUS) -> diem dat goc roll/pitch, rate yaw, luc day theo che do bay.
 * TEST: xuat thang can ga ra ESC. SAFETY: dua setpoint ve 0. */
void Receiver_Mapping(DroneSensor_t *sensor, ControlSignals_t *signals, SystemMode_t mode);

#endif /* APP_2_GUIDANCE_SETPOINT_GENERATOR_H_ */
