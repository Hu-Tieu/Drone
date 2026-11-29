#ifndef APP_5_SUPERVISOR_GROUND_DETECTOR_H_
#define APP_5_SUPERVISOR_GROUND_DETECTOR_H_

/* Phat hien drone dang o dat hay da cat canh. */
#include "flight_types.h"

/* 1 = drone coi nhu con tren dat (thrust thap / chua xac nhan cat canh),
 * thanh phan I cua vong rate/angle dang bi khoa */
uint8_t Scheduler_IsOnGround(void);
/* Cap nhat trang thai dat / bay (goi moi mau gyro) */
void GroundDetector_Update(const ControlSystem_t *sys, uint8_t pid_active);
/* Tren dat: giu I = 0 cho vong rate/angle */
void GroundDetector_FreezeIntegrators(ControlSystem_t *sys);

#endif /* APP_5_SUPERVISOR_GROUND_DETECTOR_H_ */
