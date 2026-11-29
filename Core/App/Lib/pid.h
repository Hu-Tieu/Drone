#ifndef APP_LIB_PID_H_
#define APP_LIB_PID_H_

#include <stdint.h>

/* ============================================================
 *                            PID
 * ============================================================ */

typedef struct {
    float kp;
    float ki;
    float kd;

    float integrator;
    float prev_error;
    float prev_measurement;
    float filtered_derivative;
    uint8_t derivative_initialized;

    float out_min;
    float out_max;
} PID_t;

void  PID_Init(PID_t *pid, float kp, float ki, float kd, float out_min, float out_max);
float PID_Update(PID_t *pid, float setpoint, float measurement, float dt,
                 uint8_t wrap_measurement);
void  PID_Reset(PID_t *pid);

#endif
