/* =====================================================================
 * angle_controller.c - vong goc roll/pitch (vong ngoai)
 *   Tan so  : 200 Hz (ANGLE_LOOP_HZ)
 *   Vao     : signals.angle_sp (2_Guidance), state.euler (attitude_estimator)
 *   Ra      : signals.rate_sp.p/q
 *   Goi boi : 6_Runtime/task_table.c -> gyro_process_sample
 * ===================================================================== */
#include "3_Control/angle_controller.h"
#include "Config/filter_params.h"
#include "Lib/math_utils.h"
#include "6_Runtime/scheduler.h"

void Angle_PID_Reset(AngleController_t *actrl)
{
    PID_Reset(&actrl->roll);
    PID_Reset(&actrl->pitch);
    PID_Reset(&actrl->yaw);
}

void Controller_Angle_Loop(AngleController_t *actrl,DroneState_t *state,
                    AngleSetpoint_t *angle_sp,RateSetpoint_t *rate_sp){
    const float dt = dt_or_nominal(state->dt_angle, 1.0f / (float)ANGLE_LOOP_HZ);

    float err_roll  = angle_sp->roll  - state->euler.x;
    float err_pitch = angle_sp->pitch - state->euler.y;

    const float DB = Controller_GetFilterTuning()->angle_deadband_rad;  /* chinh tu PC, mac dinh 0 */

    // ===== ROLL =====
    if (fabsf(err_roll) > DB)
    {
        rate_sp->p = PID_Update(&actrl->roll, angle_sp->roll, state->euler.x,
                                dt, 1U);
    }
    else
    {
        rate_sp->p = 0.0f;
        actrl->roll.integrator = 0.0f;
    }

    // ===== PITCH =====
    if (fabsf(err_pitch) > DB)
    {
        rate_sp->q = PID_Update(&actrl->pitch, angle_sp->pitch, state->euler.y,
                                dt, 1U);
    }
    else
    {
        rate_sp->q = 0.0f;
        actrl->pitch.integrator = 0.0f;
    }
}
