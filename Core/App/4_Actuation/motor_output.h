#ifndef APP_4_ACTUATION_MOTOR_OUTPUT_H_
#define APP_4_ACTUATION_MOTOR_OUTPUT_H_

/* Xuat lenh ra ESC. */
#include "flight_types.h"

/* omega mong muon -> duty ESC (mo hinh nghich motor, chia Vbat) */
void Motor_Inverse_Model(MotorCommand_t *motor_desired,MotorCommand_t *u_esc,float Vbat);
/* Kep duty [0,1] -> CCR -> PWM 4 motor */
void ESC_Output(MotorCommand_t *u_esc);
/* Dat duty 4 motor = 0 (chua xuat, goi ESC_Output sau) */
void ESC_Force(MotorCommand_t *u_esc);

#endif /* APP_4_ACTUATION_MOTOR_OUTPUT_H_ */
