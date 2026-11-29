#ifndef APP_LIB_PID_H_
#define APP_LIB_PID_H_

/* PID: D tren phep do (khong giat khi doi setpoint) + LPF D, anti-windup kep */
#include <stdint.h>

/* ============================================================
 *                      PID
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
/* wrap_measurement = 1: dao ham tren goc (wrap +-pi) */
float PID_Update(PID_t *pid, float setpoint, float measurement, float dt,
                 uint8_t wrap_measurement);
/* Xoa tich phan + trang thai dao ham (giu kp/ki/kd, gioi han) */
void  PID_Reset(PID_t *pid);

#endif /* APP_LIB_PID_H_ */
