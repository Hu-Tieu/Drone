#ifndef APP_3_CONTROL_COMMAND_COMPOSE_H_
#define APP_3_CONTROL_COMMAND_COMPOSE_H_

/* Ghep lenh cuoi cho mixer: torque = PID + feedforward, thrust bu nghieng. */
#include "flight_types.h"

/* Torque feedforward roll/pitch [N*m] tu PC: bu torque lech co dinh (trong tam
 * lech, luc day motor khong deu) de luc cat canh khong phai cho I tich luy.
 * Gia tri la torque can o hover (thrust = m*g); mixer nhan
 * ff * clamp(thrust / (m*g), 0, TORQUE_FF_THRUST_RATIO_MAX) vi torque do trong
 * tam lech = thrust * do lech -> tang dan theo ga, = 0 khi motor tat.
 * Giu qua reset sensor, ve 0 khi tat nguon. */
#define TORQUE_FF_MAX_NM            0.3f
#define TORQUE_FF_THRUST_RATIO_MAX  1.5f
/* 1 = hop le va da ap dung, 0 = NaN / vuot +-TORQUE_FF_MAX_NM -> giu cu */
uint8_t Controller_SetTorqueFF(float tau_x, float tau_y);
/* torque_ff = ff * ti le thrust, torque_total = torque_pid + torque_ff.
 * thrust = luc day dua vao mixer [N]. Goi sau Controller_Rate_Loop. */
void Controller_ComputeTorqueTotal(ControlSystem_t *sys, float thrust);

/* Luc day dua cho mixer: thrust_sp / (cos roll cos pitch), chi khi da bay,
 * toi da tilt_comp_max lan (FlightTuning_t). Dung goc estimator (chua tru trim). */
float Control_TiltCompensatedThrust(const ControlSystem_t *sys);

#endif /* APP_3_CONTROL_COMMAND_COMPOSE_H_ */
