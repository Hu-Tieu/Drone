/* ============================================================
 *            pid.c - bo dieu khien PID dung chung
 * ============================================================ */
#include "Lib/pid.h"
#include "Lib/math_utils.h"

#define PID_DERIVATIVE_CUTOFF_HZ 30.0f
#define PID_DERIVATIVE_OUTPUT_LIMIT_FRACTION 0.25f

/* ============================================================
 *                     PID INITIALIZATION
 * ============================================================ */
void PID_Init(PID_t *pid, float kp, float ki, float kd,
                     float out_min, float out_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    pid->integrator = 0.0f;
    pid->prev_error = 0.0f;
    pid->prev_measurement = 0.0f;
    pid->filtered_derivative = 0.0f;
    pid->derivative_initialized = 0U;

    pid->out_min = out_min;
    pid->out_max = out_max;
}

/* ============================================================
 *                         PID UPDATE
 * ============================================================ */
float PID_Update(PID_t *pid, float setpoint, float measurement, float dt,
                        uint8_t wrap_measurement)
{
    /* ============================================================
     *                          1. Error
     * ============================================================ */
    float error = setpoint - measurement;

    /* ============================================================
     *                      2. Proportional
     * ============================================================ */
    float P = pid->kp * error;

    /* ============================================================
     *               3. Integral (with anti-windup)
     * ============================================================ */
    pid->integrator += error * dt;

    float I = pid->ki * pid->integrator;

    if (pid->derivative_initialized == 0U)
    {
        pid->prev_measurement = measurement;
        pid->filtered_derivative = 0.0f;
        pid->derivative_initialized = 1U;
    }
    else
    {
        float measurement_delta = measurement - pid->prev_measurement;
        if (wrap_measurement != 0U)
            measurement_delta = wrap_pi(measurement_delta);

        const float derivative = -measurement_delta / dt;
        const float tau = 1.0f / (2.0f * M_PI * PID_DERIVATIVE_CUTOFF_HZ);
        const float alpha = dt / (tau + dt);

        pid->prev_measurement = measurement;
        pid->filtered_derivative += alpha * (derivative - pid->filtered_derivative);
    }

    float D = pid->kd * pid->filtered_derivative;
    const float d_limit = fminf(fabsf(pid->out_min), fabsf(pid->out_max)) *
                          PID_DERIVATIVE_OUTPUT_LIMIT_FRACTION;
    D = clampf(D, -d_limit, d_limit);

    /* ============================================================
     *                       5. Raw output
     * ============================================================ */
    float output = P + I + D;

    /* ============================================================
     *                       6. Saturation
     * ============================================================ */
    if (output > pid->out_max)
    {
        output = pid->out_max;

        if (error > 0.0f)
            pid->integrator -= error * dt;
    }
    else if (output < pid->out_min)
    {
        output = pid->out_min;

        if (error < 0.0f)
            pid->integrator -= error * dt;
    }

    /* ============================================================
     *                  7. Store previous error
     * ============================================================ */
    pid->prev_error = error;

    return output;
}

 /* ============================================================
  *                    PID INTEGRATOR RESET
  * ============================================================ */

void PID_Reset(PID_t *pid)
{
    pid->integrator = 0.0f;
    pid->prev_error = 0.0f;
    pid->prev_measurement = 0.0f;
    pid->filtered_derivative = 0.0f;
    pid->derivative_initialized = 0U;
}
