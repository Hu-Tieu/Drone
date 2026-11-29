/* =====================================================================
 * motor_mixer.c - chia luc day + momen ra 4 motor
 *   Tan so  : 400 Hz
 *   Vao     : signals.torque_total, thrust (command_compose)
 *   Ra      : signals.motor_desired (omega tung motor)
 *   Goi boi : 6_Runtime/task_table.c -> gyro_process_sample
 * ===================================================================== */
#include "4_Actuation/motor_mixer.h"
#include "Lib/math_utils.h"

/* ---------------- KF online ----------------
 * Mixer dung g_kf thay cho hang KF. Giu qua reset sensor, ve KF khi tat nguon. */
static float g_kf = KF;
static uint8_t g_kf_received = 0U;

uint8_t Controller_SetKF(float kf)
{
    if (!(kf >= KF_ONLINE_MIN) || !(kf <= KF_ONLINE_MAX))   /* chan ca NaN */
        return 0U;
    g_kf = kf;
    g_kf_received = 1U;
    return 1U;
}

float Controller_GetKF(void)
{
    return g_kf;
}

uint8_t Controller_KFReceived(void)
{
    return g_kf_received;
}

void Motor_Mixer(Torque_t *torque_total,
                 float thrust_sp,
                 MotorCommand_t *motor_desired)
{
    float arm_projection = ARM_LENGTH / sqrtf(2.0f);

    /* Base thrust → omega^2 */
    const float kf = g_kf;   /* KF online (Controller_SetKF), mac dinh = KF */
    float T  = thrust_sp / (4.0f * kf);

    /* Torque → omega^2 contribution */
    float Tx = torque_total->tau_x / (4.0f * arm_projection * kf);
    float Ty = torque_total->tau_y / (4.0f * arm_projection * kf);
    float Tz = torque_total->tau_z / (4.0f * KM);

    /* Compute omega^2 */
    float w2_fl = T + Tx + Ty + Tz;
    float w2_fr = T - Tx + Ty - Tz;
    float w2_bl = T + Tx - Ty - Tz;
    float w2_br = T - Tx - Ty + Tz;

    /* Safe sqrt */
    float w_fl = safe_sqrtf(w2_fl);
    float w_fr = safe_sqrtf(w2_fr);
    float w_bl = safe_sqrtf(w2_bl);
    float w_br = safe_sqrtf(w2_br);

    /* Saturation */
    motor_desired->fl = clampf(w_fl, W_MIN, W_MAX);
    motor_desired->fr = clampf(w_fr, W_MIN, W_MAX);
    motor_desired->bl = clampf(w_bl, W_MIN, W_MAX);
    motor_desired->br = clampf(w_br, W_MIN, W_MAX);
}
