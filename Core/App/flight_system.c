/* ============================================================
 *    flight_system.c - khoi tao toan he thong dieu khien
 * ============================================================ */
#include "flight_system.h"

/* ============================================================
 *                 CONTROLLER INITIALIZATION
 * ============================================================ */
void FlightSystem_Init(ControlSystem_t *sys)
{
    /* ============================================================
     *           0. Local Shortcuts (readability layer)
     * ============================================================ */
    AttitudeEstimator_t *est   = &sys->estimator;
    AngleController_t   *actrl = &sys->angle_ctrl;
    RateController_t    *rctrl = &sys->rate_ctrl;
    ControlSignals_t    *sig   = &sys->signals;

    /* ============================================================
     *                     1. ESTIMATOR LAYER
     * ============================================================ */
    const float gyro_dt    = 1.0f / (float)GYRO_UPDATE_HZ;
    const float accele_dt  = 1.0f / (float)ACCEL_UPDATE_HZ;
    const float mag_dt     = 1.0f / (float)MAG_UPDATE_HZ;
    const float baro_dt    = 1.0f / (float)BARO_UPDATE_HZ;
    const FilterTuning_t *ft = FilterParams_Get();

    CF_Init(&est->phi,   ft->cf_alpha_ground, gyro_dt);
    CF_Init(&est->theta, ft->cf_alpha_ground, gyro_dt);
    CF_Init(&est->psi,   ft->cf_alpha_ground, gyro_dt);
    InsApp_Init();
    AttSrc_Reset(&sys->att_src);

    LPF_FirstOrder_Init(&sys->accel_lpf.ax, ft->accel_cutoff_hz, accele_dt);
    LPF_FirstOrder_Init(&sys->accel_lpf.ay, ft->accel_cutoff_hz, accele_dt);
    LPF_FirstOrder_Init(&sys->accel_lpf.az, ft->accel_cutoff_hz, accele_dt);

    LPF_SecondOrder_Init(&sys->gyro_lpf.p, ft->gyro_cutoff_hz, gyro_dt);
    LPF_SecondOrder_Init(&sys->gyro_lpf.q, ft->gyro_cutoff_hz, gyro_dt);
    LPF_SecondOrder_Init(&sys->gyro_lpf.r, ft->gyro_cutoff_hz, gyro_dt);

    LPF_FirstOrder_Init(&sys->mag_lpf.mx, 5.0f, mag_dt);
    LPF_FirstOrder_Init(&sys->mag_lpf.my, 5.0f, mag_dt);
    LPF_FirstOrder_Init(&sys->mag_lpf.mz, 5.0f, mag_dt);

    LPF_FirstOrder_Init(&sys->baro_lpf, 5.0f, baro_dt);

    (void)IMU_ReadMagBlocking(&sys->sensor.imu);
    sys->estimator.psi.angle = -atan2f(sys->sensor.imu.my, sys->sensor.imu.mx);
    sys->state.euler.z = sys->estimator.psi.angle;

    /* ============================================================
     *              2. ANGLE CONTROLLER (Outer Loop)
     * ============================================================ */
    PID_Init(&actrl->roll,  ROLL_KP, ROLL_KI, ROLL_KD,  -30.0f, 30.0f);
    PID_Init(&actrl->pitch, PITCH_KP, PITCH_KI, PITCH_KD,  -30.0f, 30.0f);
    PID_Init(&actrl->yaw,   YAW_KP, YAW_KI, YAW_KD, -30.0f, 30.0f);

    /* ============================================================
     *              3. RATE CONTROLLER (Inner Loop)
     * ============================================================ */
    PID_Init(&rctrl->p, P_KP,  P_KI,  P_KD,  -10.0f, 10.0f);
    PID_Init(&rctrl->q, Q_KP,  Q_KI,  Q_KD,  -10.0f, 10.0f);
    PID_Init(&rctrl->r, R_KP,  R_KI, R_KD, -10.0f, 10.0f);

    /* ============================================================
     *           4. INERTIA MODEL (Physical parameters)
     * ============================================================ */

    /* ============================================================
     *                   5. FEEDFORWARD TORQUE
     * ============================================================ */

    /* ============================================================
     *                 6. CONTROL PIPELINE RESET
     * ============================================================ */

    /* ============================================================
     *                      Angle setpoints
     * ============================================================ */
    sig->angle_sp.roll  = 0.0f;
    sig->angle_sp.pitch = 0.0f;
    sig->angle_sp.yaw   = 0.0f;

    /* ============================================================
     *                       Rate setpoints
     * ============================================================ */
    sig->rate_sp.p = 0.0f;
    sig->rate_sp.q = 0.0f;
    sig->rate_sp.r = 0.0f;

    /* ============================================================
     *                       Torque values
     * ============================================================ */
    sig->torque_pid.tau_x   = 0.0f;
    sig->torque_pid.tau_y   = 0.0f;
    sig->torque_pid.tau_z   = 0.0f;

    sig->torque_ff.tau_x    = 0.0f;
    sig->torque_ff.tau_y    = 0.0f;
    sig->torque_ff.tau_z    = 0.0f;

    sig->torque_total.tau_x = 0.0f;
    sig->torque_total.tau_y = 0.0f;
    sig->torque_total.tau_z = 0.0f;

    /* ============================================================
     *                           Thrust
     * ============================================================ */
    sig->thrust_sp = 0.0f;
    sig->thrust_manual = 0.0f;
    sig->throttle_stick = 0.0f;
    sig->alt_hold_active = 0U;
    sig->roll_manual = 0.0f;
    sig->pitch_manual = 0.0f;
    sig->pos_hold_active = 0U;
    sig->position_sp.z = 0.0f;
    sig->velocity_sp.vz = 0.0f;

    /* ============================================================
     *                 Altitude estimator / hold
     * ============================================================ */
    PID_Init(&sys->position_ctrl.z, ALT_POS_KP, 0.0f, 0.0f, -ALT_VZ_MAX, ALT_VZ_MAX);
    PID_Init(&sys->velocity_ctrl.vz, ALT_VEL_KP, ALT_VEL_KI, ALT_VEL_KD,
             -ALT_ACC_MAX, ALT_ACC_MAX);
    AltEst_Reset(&sys->alt_est);
    AltSrc_Reset(&sys->alt_src);
    sys->alt_hold.engaged = 0U;
    sys->alt_hold.hover_thrust = 0.0f;
    sys->alt_hold.thrust_engage = 0.0f;
    sys->alt_hold.blend = 1.0f;
    sys->alt_hold.releasing = 0U;
    sys->alt_hold.release_t = 0.0f;
    sys->alt_hold.thrust_release = 0.0f;
    sys->alt_hold.stick_center = ALT_STICK_CENTER;
    PosHold_Reset(&sys->pos_hold);

    /* ============================================================
     *                       Motor commands
     * ============================================================ */
    sig->motor_desired.fl = 0.0f;
    sig->motor_desired.fr = 0.0f;
    sig->motor_desired.bl = 0.0f;
    sig->motor_desired.br = 0.0f;

    sig->u_esc.fl = 0.0f;
    sig->u_esc.fr = 0.0f;
    sig->u_esc.bl = 0.0f;
    sig->u_esc.br = 0.0f;

    /* ============================================================
     *                  Reset/Calibration state
     * ============================================================ */
    sys->state.euler_offset.x = 0.0f;
    sys->state.euler_offset.y = 0.0f;
    sys->state.euler_offset.z = 0.0f;

    sys->state.accel_offset.x = 0.0f;
    sys->state.accel_offset.y = 0.0f;
    sys->state.accel_offset.z = 0.0f;

    sys->state.rate_offset.x = 0.0f;
    sys->state.rate_offset.y = 0.0f;
    sys->state.rate_offset.z = 0.0f;

    sys->reset_calib.angle_active = 0U;
    sys->reset_calib.rate_active = 0U;
    sys->reset_calib.angle_count = 0U;
    sys->reset_calib.rate_count = 0U;
    sys->reset_calib.angle_sum_x = 0.0f;
    sys->reset_calib.angle_sum_y = 0.0f;
    sys->reset_calib.angle_accel_sum_x = 0.0f;
    sys->reset_calib.angle_accel_sum_y = 0.0f;
    sys->reset_calib.angle_accel_sum_x_raw = 0.0f;
    sys->reset_calib.angle_accel_sum_y_raw = 0.0f;
    sys->reset_calib.angle_accel_sum_z_raw = 0.0f;
    sys->reset_calib.rate_sum_p = 0.0f;
    sys->reset_calib.rate_sum_q = 0.0f;
    sys->reset_calib.rate_sum_r = 0.0f;

    Calibration_RequestAngle(sys);
    Calibration_RequestRate(sys);
}
