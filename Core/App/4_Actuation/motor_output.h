#ifndef APP_4_ACTUATION_MOTOR_OUTPUT_H_
#define APP_4_ACTUATION_MOTOR_OUTPUT_H_

#include "flight_types.h"

void Motor_Inverse_Model(MotorCommand_t *motor_desired,MotorCommand_t *u_esc,float Vbat);
void ESC_Output(MotorCommand_t *u_esc);
void ESC_Force(MotorCommand_t *u_esc);

#endif
