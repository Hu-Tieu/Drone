#ifndef APP_3_CONTROL_RATE_CONTROLLER_H_
#define APP_3_CONTROL_RATE_CONTROLLER_H_

/* Vong trong: sai so toc do goc -> momen. */
#include "flight_types.h"
#include "Lib/pid.h"

#define P_KP                    0.0f
#define P_KI                    0.0f
#define P_KD                    0.0f

#define Q_KP                    0.0f
#define Q_KI                    0.0f
#define Q_KD                    0.0f

#define R_KP                    0.0f
#define R_KI                    0.0f
#define R_KD                    0.0f

typedef struct {
    PID_t p;
    PID_t q;
    PID_t r;
} RateController_t;

void Rate_PID_Reset(RateController_t *rctrl);
void Torque_PID_Reset(Torque_t *torque_pid);
void Controller_Rate_Loop(RateController_t *rctrl, DroneState_t *state, Torque_t *torque_pid, RateSetpoint_t *rate_sp);

#endif /* APP_3_CONTROL_RATE_CONTROLLER_H_ */
