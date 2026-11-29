#ifndef APP_4_ACTUATION_MOTOR_OUTPUT_H_
#define APP_4_ACTUATION_MOTOR_OUTPUT_H_

#include "flight_types.h"

void MotorOutput_InverseModel(MotorCommand_t *motor_desired,MotorCommand_t *u_esc,float Vbat);
void MotorOutput_Write(MotorCommand_t *u_esc);
void MotorOutput_SetZero(MotorCommand_t *u_esc);

#endif
