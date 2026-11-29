#ifndef APP_4_ACTUATION_MOTOR_MIXER_H_
#define APP_4_ACTUATION_MOTOR_MIXER_H_

#include "flight_types.h"
#include "Config/vehicle_params.h"

#define KF_ONLINE_MIN           (0.25f * KF)
#define KF_ONLINE_MAX           (4.0f * KF)
uint8_t Controller_SetKF(float kf);
float   Controller_GetKF(void);
uint8_t Controller_KFReceived(void);

void Motor_Mixer(Torque_t *torque_total, float thrust_sp, MotorCommand_t *motor_desired);

#endif
