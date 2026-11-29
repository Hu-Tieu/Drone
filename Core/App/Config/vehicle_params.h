#ifndef APP_CONFIG_VEHICLE_PARAMS_H_
#define APP_CONFIG_VEHICLE_PARAMS_H_

/* Thong so vat ly cua drone (hang so, doi khi doi phan cung). */

/* =========================================================
 * Quadcopter Physical Parameters
 * ========================================================= */

/* ================= Geometry ================= */
#define ARM_LENGTH              0.215f      // Distance from CoG to each motor (m)

/* ================= Mass & Gravity ================= */
#define DRONE_MASS              1.58f       // kg
#define GRAVITY                 9.807f      // m/s^2

/* ================= Inertia Matrix (kg·m^2) ================= */
#define Jxx                     0.01438644f     // Moment of inertia around X axis
#define Jyy                     0.01518077f     // Moment of inertia around Y axis
#define Jzz                     0.02827181f     // Moment of inertia around Z axis

/* ================= Aerodynamic Coefficients ================= */
/* Thrust model: F = KF * omega^2 */
#define KF                      1.22e-5f    // N / (rad/s)^2

/* Drag torque model: Tau_z = KM * omega^2 */
#define KM                      1.05e-7f     // N·m / (rad/s)^2

/* ================= Motor Characteristics ================= */
#define MOTOR_COUNT             4
#define MOTOR_THRUST_MAX_N      10.6f       // 1 motor at PWM100 (N)
#define THRUST_HEADROOM         0.8f        // Use 80% max thrust for control authority

/* ================= Motor Speed Limits ================= */
#define W_MIN                   0.0f        // rad/s
#define W_MAX                   1200.0f      // rad/s (adjust to your motor)

/* ================= PWM / Duty Limits ================= */
#define DUTY_MIN                0.0f
#define DUTY_MAX                1.0f

/* ================= Battery Protection ================= */
#define VBAT_MIN                10.5f        // Avoid division by zero

/* ================= Motor Inverse Model ================= */
#define A_COEFF                 4.715248338627949e-06
#define B_COEFF                 0.007846454313235452
#define C_COEFF                 0.001f

#endif /* APP_CONFIG_VEHICLE_PARAMS_H_ */
