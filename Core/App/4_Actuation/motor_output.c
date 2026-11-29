/* =====================================================================
 * motor_output.c - omega -> duty -> PWM ESC
 *   Tan so  : 400 Hz (va moi khi Supervisor can tat motor)
 *   Vao     : signals.motor_desired, sensor.battery
 *   Ra      : signals.u_esc, PWM TIM (Drivers/PWM)
 *   Goi boi : task_table.c, 5_Supervisor/fault_watchdog.c
 * ===================================================================== */
#include "4_Actuation/motor_output.h"
#include "Config/vehicle_params.h"
#include "Lib/math_utils.h"
#include "PWM/PWM.h"

static inline float clamp(float duty)
{
    return (duty < 0.0f) ? 0.0f : (duty > 1.0f) ? 1.0f : duty;
}

void ESC_Force(MotorCommand_t *u_esc) {
    u_esc->fl = 0.0f;
    u_esc->fr = 0.0f;
    u_esc->bl = 0.0f;
    u_esc->br = 0.0f;
}

void Motor_Inverse_Model(MotorCommand_t *motor_desired,
                         MotorCommand_t *u_esc,
                         float Vbat)
{


    float u_fl = (A_COEFF * motor_desired->fl * motor_desired->fl
                 + B_COEFF * motor_desired->fl);

    float u_fr = (A_COEFF * motor_desired->fr * motor_desired->fr
                 + B_COEFF * motor_desired->fr);

    float u_bl = (A_COEFF * motor_desired->bl * motor_desired->bl
                 + B_COEFF * motor_desired->bl);

    float u_br = (A_COEFF * motor_desired->br * motor_desired->br
                 + B_COEFF * motor_desired->br);

    /* Safe division */
    u_esc->fl = safe_divf(u_fl, Vbat, VBAT_MIN);
    u_esc->fr = safe_divf(u_fr, Vbat, VBAT_MIN);
    u_esc->bl = safe_divf(u_bl, Vbat, VBAT_MIN);
    u_esc->br = safe_divf(u_br, Vbat, VBAT_MIN);

}

void ESC_Output(MotorCommand_t *u_esc) {

    // Clamp duty về [0,1]
    // Bảo vệ ESC và tránh overflow PWM
    float u_fl = clamp(u_esc->fl);
    float u_fr = clamp(u_esc->fr);
    float u_bl = clamp(u_esc->bl);
    float u_br = clamp(u_esc->br);

    // Mapping duty (0-1) sang giá trị CCR PWM
    uint16_t ccr_fl = (uint16_t)(u_fl * (CCR_MAX - CCR_MIN) + CCR_MIN);
    uint16_t ccr_fr = (uint16_t)(u_fr * (CCR_MAX - CCR_MIN) + CCR_MIN);
    uint16_t ccr_bl = (uint16_t)(u_bl * (CCR_MAX - CCR_MIN) + CCR_MIN);
    uint16_t ccr_br = (uint16_t)(u_br * (CCR_MAX - CCR_MIN) + CCR_MIN);

    // Xuất PWM cho 4 motor
    PWM_Motor_Write_All(ccr_fl, ccr_fr, ccr_bl, ccr_br);
}
