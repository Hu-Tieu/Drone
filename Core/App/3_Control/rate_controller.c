/* =====================================================================
 * rate_controller.c - vong toc do goc p/q/r (vong trong)
 *   Tan so  : 400 Hz (RATE_LOOP_HZ)
 *   Vao     : signals.rate_sp (angle_controller / tay cam yaw), state.omega_body
 *   Ra      : signals.torque_pid
 *   Goi boi : 6_Runtime/task_table.c -> gyro_process_sample
 * ===================================================================== */
#include "3_Control/rate_controller.h"
#include "Lib/math_utils.h"
#include "6_Runtime/scheduler.h"

void Rate_PID_Reset(RateController_t *rctrl)
{
    PID_Reset(&rctrl->p);
    PID_Reset(&rctrl->q);
    PID_Reset(&rctrl->r);
}

/* =========================================================
 *              TORQUE RESET (Output Reset)
 * ========================================================= */
void Torque_PID_Reset(Torque_t *torque_pid)
{
    torque_pid->tau_x = 0.0f;
    torque_pid->tau_y = 0.0f;
    torque_pid->tau_z = 0.0f;
}

void Controller_Rate_Loop(RateController_t *rctrl, DroneState_t *state, Torque_t *torque_pid, RateSetpoint_t *rate_sp) {
    const float dt = dt_or_nominal(state->dt_rate, 1.0f / (float)RATE_LOOP_HZ);

    torque_pid->tau_x = PID_Update(&rctrl->p, rate_sp->p, state->omega_body.x, dt, 0U);
    torque_pid->tau_y = PID_Update(&rctrl->q, rate_sp->q, state->omega_body.y, dt, 0U);
    torque_pid->tau_z = PID_Update(&rctrl->r, rate_sp->r, state->omega_body.z, dt, 0U);

}
