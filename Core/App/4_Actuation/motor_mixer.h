#ifndef APP_4_ACTUATION_MOTOR_MIXER_H_
#define APP_4_ACTUATION_MOTOR_MIXER_H_

#include "flight_types.h"
#include "Config/vehicle_params.h"

#define KF_ONLINE_MIN           (0.25f * KF)
#define KF_ONLINE_MAX           (4.0f * KF)
uint8_t Mixer_SetKF(float kf);
float   Mixer_GetKF(void);
uint8_t Mixer_KFReceived(void);

void Mixer_Compute(Torque_t *torque_total, float thrust_sp, MotorCommand_t *motor_desired);

#endif
