#ifndef APP_4_ACTUATION_MOTOR_MIXER_H_
#define APP_4_ACTUATION_MOTOR_MIXER_H_

/* Mixer quad X. */
#include "flight_types.h"
#include "Config/vehicle_params.h"

/* KF online (thrust = KF * omega^2) dung trong Motor_Mixer. Gioi han an toan: */
#define KF_ONLINE_MIN           (0.25f * KF)
#define KF_ONLINE_MAX           (4.0f * KF)
/* 1 = hop le va da ap dung, 0 = ngoai [KF_ONLINE_MIN, KF_ONLINE_MAX] -> giu cu */
uint8_t Controller_SetKF(float kf);
float   Controller_GetKF(void);
/* 1 = da nhan KF tu PC tu luc khoi dong */
uint8_t Controller_KFReceived(void);

/* Quad X: thrust tong + momen -> toc do goc 4 motor [rad/s] (qua omega^2) */
void Motor_Mixer(Torque_t *torque_total, float thrust_sp, MotorCommand_t *motor_desired);

#endif /* APP_4_ACTUATION_MOTOR_MIXER_H_ */
