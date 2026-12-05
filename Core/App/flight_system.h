#ifndef APP_FLIGHT_SYSTEM_H_
#define APP_FLIGHT_SYSTEM_H_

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
#include "1_Estimation/ins_ekf/ins_app.h"
#include "1_Estimation/attitude_source.h"
#include "1_Estimation/altitude_source.h"

#include "2_Guidance/setpoint_generator.h"

#include "3_Control/angle_controller.h"
#include "3_Control/rate_controller.h"
#include "3_Control/altitude_hold.h"
#include "3_Control/position_hold.h"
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
 *                    MAIN CONTROL SYSTEM
 * ============================================================ */

struct ControlSystem_t {
    /* ============================================================
     *                      Raw sensor input
     * ============================================================ */
    DroneSensor_t sensor;
    DroneState_t state;
    /* ============================================================
     *                      Low-pass Filters
     * ============================================================ */
    AccelLPF_t accel_lpf;
    GyroLPF_t gyro_lpf;
    MagLPF_t mag_lpf;
    FirstOrderLPF_t baro_lpf;
    /* ============================================================
     *                     Estimation result
     * ============================================================ */
    AttitudeEstimator_t estimator;
    AttSrc_t att_src;
    Vec3f_t attitude;
    Vec3f_t rates;
    GpsNav_t gps_nav;

    /* ============================================================
     *                        Controllers
     * ============================================================ */
    AngleController_t angle_ctrl;
    RateController_t  rate_ctrl;
    VelocityController_t velocity_ctrl;
    PositionController_t position_ctrl;


    /* ============================================================
     *                      Control signals
     * ============================================================ */
    ControlSignals_t signals;

    /* ============================================================
     *              Runtime reset/calibration state
     * ============================================================ */
    ResetCalibration_t reset_calib;

    /* ============================================================
     *                          Altitude
     * ============================================================ */
    AltitudeEstimator_t alt_est;
    AltSrc_t alt_src;
    AltHold_t alt_hold;
    PosHold_t pos_hold;
};

void FlightSystem_Init(ControlSystem_t *sys);

#endif
