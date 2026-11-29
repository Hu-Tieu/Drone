#ifndef APP_5_SUPERVISOR_FLIGHT_MODE_H_
#define APP_5_SUPERVISOR_FLIGHT_MODE_H_

/* Che do bay + dieu kien ARM. */
#include "flight_types.h"
#include "5_Supervisor/system_mode.h"

/* Che do hien tai (SAFETY/TEST/IDLE/FLIGHT...) */
SystemMode_t Scheduler_GetMode(void);
/* Cau hinh vong nao duoc chay o che do hien tai (mode_table) */
const ModeConfig_t *FlightMode_GetConfig(void);
/* Ep ve SAFETY; allow_rearm = 0: khong cho ARM lai (IMU loi luc boot) */
void Scheduler_ForceSafetyMode(uint8_t allow_rearm);
/* Che do tay cam yeu cau -> kiem tra dieu kien ARM -> doi che do (reset PID khi doi) */
void FlightMode_HandleRequest(ControlSystem_t *sys, SystemMode_t requested_mode);
/* 1 = vong PID duoc chay: khong TEST, mode bat rate, thrust >= pid_enable_ratio * m g */
uint8_t FlightMode_PidEnabled(const ControlSystem_t *sys);

#endif /* APP_5_SUPERVISOR_FLIGHT_MODE_H_ */
