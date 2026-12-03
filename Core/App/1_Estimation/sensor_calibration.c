/* ============================================================
 * sensor_calibration.c - hieu chuan bias gyro / goc accel / trim
 * ============================================================ */
#include "1_Estimation/sensor_calibration.h"
#include "flight_system.h"

#define RESET_CALIB_SAMPLES 800U

#if ACCEL_OFFSET_FROM_PC_ENABLE
static void accel_level_angles_now(const ControlSystem_t *sys, float *phi, float *theta)
{
    const float ax = sys->sensor.imu.ax;
    const float ay = sys->sensor.imu.ay;
    const float az = sys->sensor.imu.az;

    *phi = atan2f(ay, az);
    *theta = atan2f(-ax, sqrtf(ay*ay + az*az));
}
#endif

static uint8_t g_trim_capture_pending = 0U;

static void apply_angle_trim(ControlSystem_t *sys)
{
#if ACCEL_OFFSET_FROM_PC_ENABLE && ANGLE_TRIM_ENABLE
    sys->state.euler_offset.x = -AccelOffset_GetTrimRoll();
    sys->state.euler_offset.y = -AccelOffset_GetTrimPitch();
#else
    sys->state.euler_offset.x = 0.0f;
    sys->state.euler_offset.y = 0.0f;
#endif
    sys->state.euler.x = wrap_pi(sys->estimator.phi.angle + sys->state.euler_offset.x);
    sys->state.euler.y = wrap_pi(sys->estimator.theta.angle + sys->state.euler_offset.y);
}

void Calibration_ApplyAccelOffset(ControlSystem_t *sys, const float offset_m_s2[3],
                                      float trim_roll_rad, float trim_pitch_rad,
                                      uint8_t capture_trim)
{
    if ((sys == NULL) || (offset_m_s2 == NULL))
    {
        return;
    }

    uint8_t offset_changed = 0U;
    float *imu_axis[3] = { &sys->sensor.imu.ax, &sys->sensor.imu.ay, &sys->sensor.imu.az };
    float *body_axis[3] = { &sys->state.accel_body.x, &sys->state.accel_body.y, &sys->state.accel_body.z };
    for (uint8_t axis = 0U; axis < 3U; axis++)
    {
        const float delta = offset_m_s2[axis] - AccelOffset_Get((AccelOffsetAxis_t)axis);
        if (fabsf(delta) > 1.0e-6f)
        {
            AccelOffset_Set((AccelOffsetAxis_t)axis, offset_m_s2[axis]);
            *imu_axis[axis] += delta;
            *body_axis[axis] += delta;
            offset_changed = 1U;
        }
    }

#if ANGLE_TRIM_ENABLE
    AccelOffset_SetTrim(trim_roll_rad, trim_pitch_rad);
    apply_angle_trim(sys);

    if (capture_trim != 0U)
        g_trim_capture_pending = 1U;
#else
    (void)trim_roll_rad;
    (void)trim_pitch_rad;
    capture_trim = 0U;
    offset_changed = 1U;
#endif

    if (offset_changed != 0U)
        InsApp_Restart();

    if ((offset_changed != 0U) || (capture_trim != 0U))
    {
        sys->reset_calib.angle_active = 0U;
        Calibration_RequestAngle(sys);
    }
}

void Calibration_RequestAngle(ControlSystem_t *sys)
{
    if (sys == NULL)
    {
        return;
    }

    if (sys->reset_calib.angle_active)
    {
        return;
    }

    sys->reset_calib.angle_active = 1U;
    sys->reset_calib.angle_count = 0U;
#if ACCEL_OFFSET_FROM_PC_ENABLE
    accel_level_angles_now(sys, &sys->estimator.phi.angle, &sys->estimator.theta.angle);
#else
    sys->estimator.phi.angle = 0.0f;
    sys->estimator.theta.angle = 0.0f;
#endif
    apply_angle_trim(sys);
    sys->state.accel_offset.x = 0.0f;
    sys->state.accel_offset.y = 0.0f;
    sys->state.accel_offset.z = 0.0f;
    sys->reset_calib.angle_sum_x = 0.0f;
    sys->reset_calib.angle_sum_y = 0.0f;
    sys->reset_calib.angle_accel_sum_x = 0.0f;
    sys->reset_calib.angle_accel_sum_y = 0.0f;
    sys->reset_calib.angle_accel_sum_x_raw = 0.0f;
    sys->reset_calib.angle_accel_sum_y_raw = 0.0f;
    sys->reset_calib.angle_accel_sum_z_raw = 0.0f;

    Calibration_Process(sys);
}

void Calibration_RequestRate(ControlSystem_t *sys)
{
    if (sys == NULL)
    {
        return;
    }

    if (sys->reset_calib.rate_active)
    {
        return;
    }

    sys->reset_calib.rate_active = 1U;
    sys->reset_calib.rate_count = 0U;
    sys->reset_calib.rate_sum_p = 0.0f;
    sys->reset_calib.rate_sum_q = 0.0f;
    sys->reset_calib.rate_sum_r = 0.0f;

    Calibration_Process(sys);
}

void Calibration_Process(ControlSystem_t *sys)
{
    if (sys == NULL)
    {
        return;
    }

    if ((sys->reset_calib.angle_active || sys->reset_calib.rate_active) &&
        (FilterParams_Get()->temp_comp != 0U) && (Prefilter_TempCompReady() == 0U))
    {
        static uint16_t s_tcomp_wait = 0U;
        if (s_tcomp_wait < CALIB_TCOMP_WAIT_SAMPLES)
        {
            s_tcomp_wait++;
            return;
        }
    }

    if (sys->reset_calib.angle_active)
    {
        sys->reset_calib.angle_sum_x += sys->estimator.phi.angle;
        sys->reset_calib.angle_sum_y += sys->estimator.theta.angle;

        float ax = sys->state.accel_body.x;
        float ay = sys->state.accel_body.y;
        float az = sys->state.accel_body.z;
        sys->reset_calib.angle_accel_sum_x += atan2f(ay, az);
        sys->reset_calib.angle_accel_sum_y += atan2f(-ax, sqrtf(ay*ay + az*az));
        sys->reset_calib.angle_accel_sum_x_raw += sys->sensor.imu.ax;
        sys->reset_calib.angle_accel_sum_y_raw += sys->sensor.imu.ay;
        sys->reset_calib.angle_accel_sum_z_raw += sys->sensor.imu.az;
        sys->reset_calib.angle_count++;

        if (sys->reset_calib.angle_count >= RESET_CALIB_SAMPLES)
        {
            float gyro_avg_x = sys->reset_calib.angle_sum_x / (float)RESET_CALIB_SAMPLES;
            float gyro_avg_y = sys->reset_calib.angle_sum_y / (float)RESET_CALIB_SAMPLES;
            float accel_avg_x = sys->reset_calib.angle_accel_sum_x / (float)RESET_CALIB_SAMPLES;
            float accel_avg_y = sys->reset_calib.angle_accel_sum_y / (float)RESET_CALIB_SAMPLES;
            float accel_raw_avg_x = sys->reset_calib.angle_accel_sum_x_raw / (float)RESET_CALIB_SAMPLES;
            float accel_raw_avg_y = sys->reset_calib.angle_accel_sum_y_raw / (float)RESET_CALIB_SAMPLES;
            float accel_raw_avg_z = sys->reset_calib.angle_accel_sum_z_raw / (float)RESET_CALIB_SAMPLES;

#if ACCEL_OFFSET_FROM_PC_ENABLE
            {
                const float g_now = sqrtf(accel_raw_avg_x * accel_raw_avg_x +
                                          accel_raw_avg_y * accel_raw_avg_y +
                                          accel_raw_avg_z * accel_raw_avg_z);
                if ((GroundDetector_IsOnGround() != 0U) &&
                    (g_now > 0.8f * GRAVITY) && (g_now < 1.2f * GRAVITY))
                {
                    sys->sensor.imu.g_est = g_now;
                    sys->state.gravity_est = g_now;
                }
            }
#else
            sys->state.accel_offset.x = accel_raw_avg_x;
            sys->state.accel_offset.y = accel_raw_avg_y;
            sys->state.accel_offset.z = accel_raw_avg_z - GRAVITY;
#endif

            (void)gyro_avg_x;
            (void)gyro_avg_y;
            sys->estimator.phi.angle = accel_avg_x;
            sys->estimator.theta.angle = accel_avg_y;
#if ACCEL_OFFSET_FROM_PC_ENABLE
            if (g_trim_capture_pending != 0U)
            {
                AccelOffset_SetTrim(accel_avg_x, accel_avg_y);
                g_trim_capture_pending = 0U;
            }
            apply_angle_trim(sys);
#else
            sys->state.euler_offset.x = -accel_avg_x;
            sys->state.euler_offset.y = -accel_avg_y;
            sys->state.euler.x = 0.0f;
            sys->state.euler.y = 0.0f;
#endif

            AttEkf_Reset(&sys->att_ekf);
            sys->reset_calib.angle_active = 0U;
            sys->reset_calib.angle_count = 0U;
            sys->reset_calib.angle_sum_x = 0.0f;
            sys->reset_calib.angle_sum_y = 0.0f;
            sys->reset_calib.angle_accel_sum_x = 0.0f;
            sys->reset_calib.angle_accel_sum_y = 0.0f;
            sys->reset_calib.angle_accel_sum_x_raw = 0.0f;
            sys->reset_calib.angle_accel_sum_y_raw = 0.0f;
            sys->reset_calib.angle_accel_sum_z_raw = 0.0f;
        }
    }

    if (sys->reset_calib.rate_active)
    {
        sys->reset_calib.rate_sum_p += sys->sensor.imu.gx;
        sys->reset_calib.rate_sum_q += sys->sensor.imu.gy;
        sys->reset_calib.rate_sum_r += sys->sensor.imu.gz;
        sys->reset_calib.rate_count++;

        if (sys->reset_calib.rate_count >= RESET_CALIB_SAMPLES)
        {
            float avg_p = sys->reset_calib.rate_sum_p / (float)RESET_CALIB_SAMPLES;
            float avg_q = sys->reset_calib.rate_sum_q / (float)RESET_CALIB_SAMPLES;
            float avg_r = sys->reset_calib.rate_sum_r / (float)RESET_CALIB_SAMPLES;

            sys->state.rate_offset.x = avg_p;
            sys->state.rate_offset.y = avg_q;
            sys->state.rate_offset.z = avg_r;

            sys->estimator.phi.bias = 0.0f;
            sys->estimator.theta.bias = 0.0f;
            sys->estimator.psi.bias = 0.0f;
            AttEkf_ResetBias(&sys->att_ekf);

            sys->reset_calib.rate_active = 0U;
            sys->reset_calib.rate_count = 0U;
            sys->reset_calib.rate_sum_p = 0.0f;
            sys->reset_calib.rate_sum_q = 0.0f;
            sys->reset_calib.rate_sum_r = 0.0f;
        }
    }
}
