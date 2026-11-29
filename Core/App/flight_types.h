#ifndef APP_FLIGHT_TYPES_H_
#define APP_FLIGHT_TYPES_H_

#include <stdint.h>
#include <math.h>
#include "IMU/imu.h"
#include "Receiver/receiver.h"
#include "GPS/gps.h"

typedef struct ControlSystem_t ControlSystem_t;

/* ============================================================
 *               SENSOR INPUT (Drivers -> App)
 * ============================================================ */
typedef struct {
    IMU_Data_t imu;
    Baro_Data_t baro;
    IBUS_ChannelData ibus;
    GPS_Data_t gps;

    float battery;
    long  distance;
} DroneSensor_t;

/* ============================================================
 *                        BASIC VECTOR
 * ============================================================ */

typedef struct {
    float x;
    float y;
    float z;
} Vec3f_t;

/* ============================================================
 *                          COMMANDS
 * ============================================================ */

typedef struct {
    float roll;
    float pitch;
    float yaw;
} AngleSetpoint_t;

typedef struct {
    float p;
    float q;
    float r;
} RateSetpoint_t;

typedef struct {
    float vx;
    float vy;
    float vz;
} VelocitySetpoint_t;

typedef struct {
    float x;
    float y;
    float z;
} PositionSetpoint_t;

typedef struct {
    float tau_x;
    float tau_y;
    float tau_z;
} Torque_t;

typedef struct {
    float fl;
    float fr;
    float bl;
    float br;
} MotorCommand_t;

typedef struct {
    float tau_x;
    float tau_y;
    float tau_z;
} FeedForward_t;

/* ============================================================
 *                          INERTIA
 * ============================================================ */

typedef struct {
    float Jx;
    float Jy;
    float Jz;
} Inertia_t;

/* ============================================================
 *                  CONTROL SIGNAL PIPELINE
 * ============================================================ */

typedef struct {
    AngleSetpoint_t angle_sp;
    RateSetpoint_t  rate_sp;
    VelocitySetpoint_t velocity_sp;
    PositionSetpoint_t position_sp;

    Torque_t torque_pid;
    Torque_t torque_ff;
    Torque_t torque_total;

    float thrust_sp;
    float thrust_manual;
    float throttle_stick;
    uint8_t alt_hold_active;

    MotorCommand_t motor_desired;
    MotorCommand_t u_esc;
} ControlSignals_t;
/* ============================================================
 *                        DRONE STATE
 * ============================================================ */

typedef struct
{
    /* ============================================================
     *                        ORIENTATION
     * ============================================================ */

    Vec3f_t euler;
    Vec3f_t euler_offset;

    /* ============================================================
     *                       ANGULAR MOTION
     * ============================================================ */

    Vec3f_t omega_body;
    Vec3f_t rate_offset;
    Vec3f_t omega_world;

    /* ============================================================
     *                    TRANSLATIONAL MOTION
     * ============================================================ */

    Vec3f_t position;
    Vec3f_t velocity;

    /* ============================================================
     *                        ACCELERATION
     * ============================================================ */

    Vec3f_t accel_body;
    Vec3f_t accel_offset;
    Vec3f_t accel_world;
    float gravity_est;

    /* ============================================================
     *                        MAGNETOMETER
     * ============================================================ */
    Vec3f_t mag;

    /* ============================================================
     *                           HEIGHT
     * ============================================================ */
    float baro_altitude;
    float lazer_altitude;

    /* ============================================================
     *                      CONTROL-RELATED
     * ============================================================ */

    float total_thrust;

    /* ============================================================
     *                         TIMING [s]
     * ============================================================ */
    float dt_gyro;
    float dt_accel;
    float dt_rate;
    float dt_angle;
    float dt_velocity;
} DroneState_t;

#endif
