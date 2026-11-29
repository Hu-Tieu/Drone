#ifndef APP_FLIGHT_SYSTEM_H_
#define APP_FLIGHT_SYSTEM_H_

/* Header tong: include file nay la co toan bo kieu + API cua App
 * (thay cho controller_main.h cu). Thu tu include = thu tu luong tin hieu. */
#include "flight_types.h"
#include "IMU/accel_offset.h"

#include "Lib/math_utils.h"
#include "Lib/lowpass_filter.h"
#include "Lib/pid.h"

#include "Config/vehicle_params.h"
#include "Config/filter_params.h"
#include "Config/flight_params.h"

#include "1_Estimation/sensor_prefilter.h"
#include "1_Estimation/sensor_calibration.h"
#include "1_Estimation/attitude_estimator.h"
#include "1_Estimation/altitude_estimator.h"
#include "1_Estimation/gps_navigation.h"

#include "2_Guidance/setpoint_generator.h"

#include "3_Control/angle_controller.h"
#include "3_Control/rate_controller.h"
#include "3_Control/altitude_hold.h"
#include "3_Control/command_compose.h"

#include "4_Actuation/motor_mixer.h"
#include "4_Actuation/motor_output.h"

#include "5_Supervisor/system_mode.h"
#include "5_Supervisor/flight_mode.h"
#include "5_Supervisor/ground_detector.h"
#include "5_Supervisor/battery_monitor.h"
#include "5_Supervisor/fault_watchdog.h"

#include "6_Runtime/scheduler.h"
#include "6_Runtime/task_table.h"
#include "6_Runtime/runtime_diag.h"

/* ============================================================
 *                      MAIN CONTROL SYSTEM
 * ============================================================ */

struct ControlSystem_t {

    /* === Raw sensor input === */
    DroneSensor_t sensor;
    DroneState_t state;
    /*=== Low-pass Filters === */
    AccelLPF_t accel_lpf;
    GyroLPF_t gyro_lpf;
    MagLPF_t mag_lpf;
    FirstOrderLPF_t baro_lpf;
    /* === Estimation result === */
    AttitudeEstimator_t estimator;
    Vec3f_t attitude;     // roll pitch yaw (deg)
    Vec3f_t rates;        // p q r (deg/s)
    GpsNav_t gps_nav;     // tinh trang GPS + home + vi tri N/E (1_Estimation/gps_navigation.h)

    /* === Controllers === */
    AngleController_t angle_ctrl;
    RateController_t  rate_ctrl;
    VelocityController_t velocity_ctrl;
    PositionController_t position_ctrl;

    Inertia_t inertia;
    FeedForward_t feedforward;

    /* === Control signals === */
    ControlSignals_t signals;

    /* === Runtime reset/calibration state === */
    ResetCalibration_t reset_calib;

    /* === Altitude === */
    AltitudeEstimator_t alt_est;
    AltHold_t alt_hold;

};

/* Khoi tao toan bo bo loc, estimator, PID, tin hieu (boot + reset sensor) */
void Controller_Init(ControlSystem_t *sys);

#endif /* APP_FLIGHT_SYSTEM_H_ */
