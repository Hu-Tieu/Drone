#ifndef APP_3_CONTROL_ANGLE_CONTROLLER_H_
#define APP_3_CONTROL_ANGLE_CONTROLLER_H_

/* Vong ngoai: sai so goc -> rate mong muon. */
#include "flight_types.h"
#include "Lib/pid.h"

#define ROLL_KP                 0.0f
#define ROLL_KI                 0.0f
#define ROLL_KD                 0.0f

#define PITCH_KP                0.0f
#define PITCH_KI                0.0f
#define PITCH_KD                0.0f

#define YAW_KP                  0.0f
#define YAW_KI                  0.0f
#define YAW_KD                  0.0f

typedef struct {
    PID_t roll;
    PID_t pitch;
    PID_t yaw;
} AngleController_t;

void Angle_PID_Reset(AngleController_t *actrl);
void Controller_Angle_Loop(AngleController_t *actrl, DroneState_t *state, AngleSetpoint_t *angle_sp,RateSetpoint_t *rate_sp);

#endif /* APP_3_CONTROL_ANGLE_CONTROLLER_H_ */
