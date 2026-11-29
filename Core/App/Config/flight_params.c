/* =====================================================================
 * flight_params.c - tham so bay chinh tu PC (cat canh, bu nghieng)
 *   Vao     : goi RX_FLIGHT_TUNING_MAGIC tu rf24.c (Scheduler_SetFlightTuning)
 *   Dung boi: 5_Supervisor (flight_mode, ground_detector), 2_Guidance, 3_Control
 * ===================================================================== */
#include "Config/flight_params.h"
#include "flight_system.h"
#include "Lib/math_utils.h"

static FlightTuning_t flight_tuning = {
    .pid_enable_ratio    = PID_ENABLE_THRUST_RATIO,
    .landed_ratio        = LANDED_THRUST_RATIO,
    .ground_return_ratio = GROUND_RETURN_THRUST_RATIO,
    .airborne_confirm_ms = AIRBORNE_CONFIRM_MS,
    .tilt_comp_max       = TILT_COMP_MAX,
    .max_tilt_rad        = MAX_TILT_ANGLE_DEG * (float)M_PI / 180.0f,
};
static uint8_t flight_tuning_received = 0U;

const FlightTuning_t *Scheduler_GetFlightTuning(void)
{
    return &flight_tuning;
}

uint8_t Scheduler_FlightTuningReceived(void)
{
    return flight_tuning_received;
}

uint8_t Scheduler_SetFlightTuning(const FlightTuning_t *tuning)
{
    if (tuning == NULL)
        return 0U;

    FlightTuning_t t = *tuning;
    t.pid_enable_ratio    = clamp_range_f(t.pid_enable_ratio, 0.1f, 1.0f);
    t.landed_ratio        = clamp_range_f(t.landed_ratio, 0.2f, 1.2f);
    /* tre: nguong quay lai mat dat phai thap hon nguong cat canh */
    t.ground_return_ratio = clamp_range_f(t.ground_return_ratio, 0.1f, t.landed_ratio);
    if (t.airborne_confirm_ms > 3000U)
        t.airborne_confirm_ms = 3000U;
    t.tilt_comp_max       = clamp_range_f(t.tilt_comp_max, 1.0f, 1.5f);
    t.max_tilt_rad        = clamp_range_f(t.max_tilt_rad, 5.0f * (float)M_PI / 180.0f,
                                        45.0f * (float)M_PI / 180.0f);
    flight_tuning = t;
    flight_tuning_received = 1U;
    return 1U;
}

float FlightParams_HoverThrust(const ControlSystem_t *sys)
{
    float gravity = (sys->sensor.imu.g_est > 0.1f)
        ? sys->sensor.imu.g_est
        : GRAVITY;
    return DRONE_MASS * gravity;
}
