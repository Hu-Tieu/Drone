#ifndef APP_FLIGHT_TYPES_H_
#define APP_FLIGHT_TYPES_H_

/* Kieu du lieu "bus tin hieu" chay giua cac khau (xem README.md):
 *   Drivers  --DroneSensor_t-->  1_Estimation  --DroneState_t-->  3_Control
 *   2_Guidance --setpoint (ControlSignals_t)-->  3_Control  --Torque_t, thrust-->
 *   4_Actuation --MotorCommand_t--> ESC */
#include <stdint.h>
#include <math.h>
#include "IMU/imu.h"
#include "Receiver/receiver.h"
#include "GPS/gps.h"

/* Struct tong cua he (dinh nghia day du trong flight_system.h). Khai bao truoc
 * de cac module nhan con tro ma khong include vong. */
typedef struct ControlSystem_t ControlSystem_t;

/* ============================================================
 *                      SENSOR INPUT (Drivers -> App)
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
 *                      BASIC VECTOR
 * ============================================================ */

typedef struct {
    float x;
    float y;
    float z;
} Vec3f_t;

/* ============================================================
 *                      COMMANDS
 * ============================================================ */

typedef struct {
    float roll;
    float pitch;
    float yaw;
} AngleSetpoint_t;

typedef struct {
    float p;  // [rad/s]
    float q;  // [rad/s]
    float r;  // [rad/s]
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
 *                      INERTIA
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

    float thrust_sp;          /* [N] luc day cuoi cung dua vao mixer */
    float thrust_manual;      /* [N] luc day tu can ga (chua qua giu do cao) */
    float throttle_stick;     /* [0..1] can ga tho (CH3) */
    uint8_t alt_hold_active;  /* 1 = thrust_sp do vong giu do cao tinh */

    MotorCommand_t motor_desired;
    MotorCommand_t u_esc;

} ControlSignals_t;
/* ============================================================
 *                      DRONE STATE
 *      Full 6DOF physical state of the vehicle
 * ============================================================ */

typedef struct
{
    /* =========================
     * ORIENTATION
     * ========================= */

    Vec3f_t euler;          // [rad]  roll (φ), pitch (θ), yaw (ψ)
    Vec3f_t euler_offset;   // [rad]  offset added after complementary filter

    /* =========================
     * ANGULAR MOTION
     * ========================= */

    Vec3f_t omega_body;     // [rad/s] body rates (p, q, r)
    Vec3f_t rate_offset;    // [rad/s] gyro rate bias removed from omega_body
    Vec3f_t omega_world;    // [rad/s] euler angle rates (φ̇, θ̇, ψ̇)

    /* =========================
     * TRANSLATIONAL MOTION
     * ========================= */

    Vec3f_t position;       // [m]    world position (x, y, z)
    Vec3f_t velocity;       // [m/s]  world velocity

    /* =========================
     * ACCELERATION
     * ========================= */

    Vec3f_t accel_body;     // [m/s²] bias-corrected accel (IMU frame)
    Vec3f_t accel_offset;   // [m/s²] static accelerometer bias removed from accel_body
    Vec3f_t accel_world;    // [m/s²] gravity-compensated world accel
    /* Estimated gravity magnitude used for compensation (m/s^2) */
    float gravity_est;

    /* =========================
     * MAGNETOMETER
     * ========================= */
    Vec3f_t mag;            // [uT]   magnetometer readings
    
    /* =========================
     * HEIGHT
     * ========================= */
    float baro_altitude;    // [m]    barometric altitude
    float lazer_altitude;   // [m]    laser rangefinder altitude

    /* =========================
     * CONTROL-RELATED
     * ========================= */

    float total_thrust;     // [N] total thrust produced by motors

    /* =========================
     * TIMING [s]
     * dt THAT giua 2 lan chay, do bang timestamp mau IMU (IMU_Data_t.t_cyc,
     * DWT CYCCNT). Gyro pipeline dat truoc khi goi tung buoc; = dt danh dinh
     * khi khong mat mau. Dung cho TICH PHAN (CF predict, PID, uoc luong do cao,
     * setpoint). Bo loc LPF van dung dt danh dinh (thiet ke cho lay mau deu).
     * 0 (sau memset) -> ham dung dt danh dinh.
     * ========================= */
    float dt_gyro;          // giua 2 mau gyro      (danh dinh 1/GYRO_UPDATE_HZ)
    float dt_accel;         // giua 2 mau accel     (1/ACCEL_UPDATE_HZ)
    float dt_rate;          // giua 2 lan rate loop (1/RATE_LOOP_HZ)
    float dt_angle;         // giua 2 lan angle loop (1/ANGLE_LOOP_HZ)
    float dt_velocity;      // giua 2 lan velocity loop (1/VELOCITY_LOOP_HZ)

} DroneState_t;

#endif /* APP_FLIGHT_TYPES_H_ */
