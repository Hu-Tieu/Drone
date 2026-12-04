/* ============================================================
 *         setpoint_generator.c - tay cam -> diem dat
 * ============================================================ */
#include "2_Guidance/setpoint_generator.h"
#include "Config/vehicle_params.h"
#include "Config/flight_params.h"
#include "3_Control/rate_controller.h"

/* ============================================================
 *                          Convert
 * ============================================================ */
void Setpoint_FromReceiver(DroneSensor_t *sensor, ControlSignals_t *signals, SystemMode_t mode) {
    float g = (sensor->imu.g_est > 0.1f) ? sensor->imu.g_est : GRAVITY;

    if (mode == SYSTEM_MODE_TEST) {
        float raw_thrust = sensor->ibus.channel[2];
        signals->thrust_sp = 0.0f;
        signals->thrust_manual = 0.0f;
        signals->throttle_stick = 0.0f;
        signals->angle_sp.roll = 0.0f;
        signals->angle_sp.pitch = 0.0f;
        signals->angle_sp.yaw = 0.0f;
        signals->rate_sp.p = 0.0f;
        signals->rate_sp.q = 0.0f;
        signals->rate_sp.r = 0.0f;
        RateCtrl_ResetTorque(&signals->torque_pid);
        signals->u_esc.fl = raw_thrust;
        signals->u_esc.fr = raw_thrust;
        signals->u_esc.bl = raw_thrust;
        signals->u_esc.br = raw_thrust;
        return;
    }

    if ((mode == SYSTEM_MODE_SAFETY) || (mode == SYSTEM_MODE_DEBUG)) {
        signals->thrust_sp = 0.0f;
        signals->thrust_manual = 0.0f;
        signals->throttle_stick = 0.0f;
        signals->rate_sp.p = 0.0f;
        signals->rate_sp.q = 0.0f;
        signals->rate_sp.r = 0.0f;
    }
    if (mode == SYSTEM_MODE_IDLE ||
        mode == SYSTEM_MODE_FLIGHT) {
        signals->throttle_stick = sensor->ibus.channel[2];
        signals->thrust_manual = sensor->ibus.channel[2] * (DRONE_MASS * g) * 2.5f;
        if (signals->alt_hold_active == 0U)
            signals->thrust_sp = signals->thrust_manual;
        const float max_tilt = FlightParams_Get()->max_tilt_rad;
        signals->roll_manual = (sensor->ibus.channel[0]-0.5f) * 2.0f * max_tilt;
        signals->pitch_manual = -(sensor->ibus.channel[1]-0.5f) * 2.0f * max_tilt;
        if (signals->pos_hold_active == 0U)
        {
            signals->angle_sp.roll = signals->roll_manual;
            signals->angle_sp.pitch = signals->pitch_manual;
        }
        signals->rate_sp.r = (sensor->ibus.channel[3]-0.5f) * 2 * M_PI/2;
    }
}
