/* =====================================================================
 * command_compose.c - ghep torque + thrust truoc mixer
 *   Tan so  : 400 Hz (sau Controller_Rate_Loop)
 *   Vao     : signals.torque_pid, thrust_sp, goc estimator, torque FF tu PC
 *   Ra      : signals.torque_ff, torque_total; thrust da bu nghieng
 *   Goi boi : 6_Runtime/task_table.c -> gyro_process_sample
 * ===================================================================== */
#include "3_Control/command_compose.h"
#include "flight_system.h"
#include "Lib/math_utils.h"

/* ---------------- Torque feedforward roll/pitch ----------------
 * Static de giu qua reset sensor (memset sys), ve 0 khi tat nguon. */
static float g_torque_ff_x = 0.0f;
static float g_torque_ff_y = 0.0f;

uint8_t Controller_SetTorqueFF(float tau_x, float tau_y)
{
    /* So sanh dang !(a <= b) de chan ca NaN */
    if (!(fabsf(tau_x) <= TORQUE_FF_MAX_NM) || !(fabsf(tau_y) <= TORQUE_FF_MAX_NM))
        return 0U;
    g_torque_ff_x = tau_x;
    g_torque_ff_y = tau_y;
    return 1U;
}

void Controller_ComputeTorqueTotal(ControlSystem_t *sys, float thrust)
{
    ControlSignals_t *sig = &sys->signals;
    float ratio = thrust / (DRONE_MASS * GRAVITY);
    ratio = clampf(ratio, 0.0f, TORQUE_FF_THRUST_RATIO_MAX);

    sig->torque_ff.tau_x = g_torque_ff_x * ratio;
    sig->torque_ff.tau_y = g_torque_ff_y * ratio;
    sig->torque_ff.tau_z = 0.0f;

    sig->torque_total.tau_x = sig->torque_pid.tau_x + sig->torque_ff.tau_x;
    sig->torque_total.tau_y = sig->torque_pid.tau_y + sig->torque_ff.tau_y;
    sig->torque_total.tau_z = sig->torque_pid.tau_z;
}

/* Luc day dua cho mixer: bu phan luc nang mat di khi nghieng (chi khi da bay).
 * Dung goc estimator (so voi phuong thang dung that, chua tru trim). */
float Control_TiltCompensatedThrust(const ControlSystem_t *sys)
{
    const float thrust = sys->signals.thrust_sp;
    if ((Scheduler_IsOnGround() != 0U) || (Scheduler_GetFlightTuning()->tilt_comp_max <= 1.0f))
        return thrust;

    const float c = cosf(sys->estimator.phi.angle) * cosf(sys->estimator.theta.angle);
    const float c_min = 1.0f / Scheduler_GetFlightTuning()->tilt_comp_max;
    return thrust / ((c > c_min) ? c : c_min);
}
