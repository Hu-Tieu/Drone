/* =====================================================================
 * sensor_calibration.c - hieu chuan bias gyro / goc accel / trim
 *   Tan so  : 1 mau moi chu ky gyro (800 Hz) khi dang hieu chuan, RESET_CALIB_SAMPLES mau
 *   Vao     : sensor.imu (tho), state.accel_body, estimator (goc CF)
 *   Ra      : state.rate_offset, accel_offset, euler_offset; goc CF ban dau
 *   Goi boi : flight_system.c (boot), task_table.c, rf24.c (lenh tu PC)
 * ===================================================================== */
#include "1_Estimation/sensor_calibration.h"
#include "flight_system.h"

#define RESET_CALIB_SAMPLES 800U   // ~1s o 800Hz, giam nhieu khi uoc luong bias

#if ACCEL_OFFSET_FROM_PC_ENABLE
/* Goc roll/pitch tuc thoi tu mau accel moi nhat (da cong offset PC) */
static void accel_level_angles_now(const ControlSystem_t *sys, float *phi, float *theta)
{
    const float ax = sys->sensor.imu.ax;
    const float ay = sys->sensor.imu.ay;
    const float az = sys->sensor.imu.az;

    *phi = atan2f(ay, az);
    *theta = atan2f(-ax, sqrtf(ay*ay + az*az));
}
#endif

/* 1 = lan reset goc tiep theo lay goc accel trung binh lam trim */
static uint8_t g_trim_capture_pending = 0U;

/* euler_offset = -trim: goc dua cho vong angle = goc uoc luong - trim */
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

void Controller_ApplyAccelCalibration(ControlSystem_t *sys, const float offset_m_s2[3],
                                      float trim_roll_rad, float trim_pitch_rad,
                                      uint8_t capture_trim)
{
    if ((sys == NULL) || (offset_m_s2 == NULL))
    {
        return;
    }

    /* Mau accel hien tai da cong offset cu -> bu phan chenh lech ngay,
     * khong doi mau IMU tiep theo. */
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
    /* Trim chi doi diem 0 cua goc, khong dung toi estimator -> an toan khi bay */
    AccelOffset_SetTrim(trim_roll_rad, trim_pitch_rad);
    apply_angle_trim(sys);

    if (capture_trim != 0U)
        g_trim_capture_pending = 1U;
#else
    /* Hanh vi truoc khi co trim: moi goi offset deu lay mau goc lai */
    (void)trim_roll_rad;
    (void)trim_pitch_rad;
    capture_trim = 0U;
    offset_changed = 1U;
#endif

    /* Chi lay mau goc lai khi offset that su doi (hoac can lay trim), de gui
     * lai trim luc dang bay khong reset estimator. */
    if ((offset_changed != 0U) || (capture_trim != 0U))
    {
        sys->reset_calib.angle_active = 0U;
        Controller_RequestAngleReset(sys);
    }
}

void Controller_RequestAngleReset(ControlSystem_t *sys)
{
    if (sys == NULL)
    {
        return;
    }

    /* Ignore duplicate reset requests while sampling is in progress. */
    if (sys->reset_calib.angle_active)
    {
        return;
    }

    sys->reset_calib.angle_active = 1U;
    sys->reset_calib.angle_count = 0U;
#if ACCEL_OFFSET_FROM_PC_ENABLE
    /* Cap nhat ngay goc nghieng that tu accel (1 mau), sau RESET_CALIB_SAMPLES
     * se thay bang gia tri trung binh. Khong lay mat dat lam 0 do. */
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

    /* Start calibration processing immediately; the scheduler will keep
     * feeding samples on subsequent gyro updates. */
    Controller_ProcessResetCalibration(sys);
}

void Controller_RequestRateReset(ControlSystem_t *sys)
{
    if (sys == NULL)
    {
        return;
    }

    /* Ignore duplicate reset requests while sampling is in progress. */
    if (sys->reset_calib.rate_active)
    {
        return;
    }

    sys->reset_calib.rate_active = 1U;
    sys->reset_calib.rate_count = 0U;
    sys->reset_calib.rate_sum_p = 0.0f;
    sys->reset_calib.rate_sum_q = 0.0f;
    sys->reset_calib.rate_sum_r = 0.0f;

    /* Start calibration processing immediately; the scheduler will keep
     * feeding samples on subsequent gyro updates. */
    Controller_ProcessResetCalibration(sys);
}

void Controller_ProcessResetCalibration(ControlSystem_t *sys)
{
    if (sys == NULL)
    {
        return;
    }

    /* Cho bu nhiet IMU co hieu luc truoc khi lay mau calib: nhiet do chip doc
     * lan dau sau ~0.64 s, calib 100 mau (~0.125 s) luc khoi dong truoc day xong
     * TRUOC do -> rate_offset / trim do tren gia tri chua bu, sau do omega nhay
     * k*(T - 30 C) (truc x ~0.2 deg/s o 45 C). Khong doc duoc nhiet (IMU loi)
     * thi sau 2 s van calib nhu cu. */
    if ((sys->reset_calib.angle_active || sys->reset_calib.rate_active) &&
        (Controller_GetFilterTuning()->temp_comp != 0U) && (Controller_TempCompReady() == 0U))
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
        /* 100 samples from the two independent attitude sources. */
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
            /* Offset accel do PC quan ly (accel_offset.c), khong lay mat dat lam chuan.
             * g_est do o Calib_Accel luc boot la |a| CHUA cong offset PC (offset den
             * sau) -> |a| da calib lech g_ref vai phan m/s^2 -> w_norm < 0.5: bias
             * khong hoc duoc nua (ket o gia tri lon) va accel keo goc yeu -> troi.
             * Lay lai g tu trung binh accel da calib khi dang nam tren dat. */
            {
                const float g_now = sqrtf(accel_raw_avg_x * accel_raw_avg_x +
                                          accel_raw_avg_y * accel_raw_avg_y +
                                          accel_raw_avg_z * accel_raw_avg_z);
                if ((Scheduler_IsOnGround() != 0U) &&
                    (g_now > 0.8f * GRAVITY) && (g_now < 1.2f * GRAVITY))
                {
                    sys->sensor.imu.g_est = g_now;
                    sys->state.gravity_est = g_now;
                }
            }
#else
            sys->state.accel_offset.x = accel_raw_avg_x;
            sys->state.accel_offset.y = accel_raw_avg_y;
            /* Dung GRAVITY co dinh: g_est do luc boot co the sai (vd do khi FOC
             * chua xong) va khong duoc cap nhat khi reset -> az lech mai. */
            sys->state.accel_offset.z = accel_raw_avg_z - GRAVITY;
#endif

            (void)gyro_avg_x;
            (void)gyro_avg_y;
            sys->estimator.phi.angle = accel_avg_x;
            sys->estimator.theta.angle = accel_avg_y;
#if ACCEL_OFFSET_FROM_PC_ENABLE
            /* Accel da duoc calib tu PC -> goc accel la goc nghieng that so voi
             * phuong thang dung (mat dat nghieng thi bao nghieng), tru trim level. */
            if (g_trim_capture_pending != 0U)
            {
                /* Mat phang motor dang duoc ke nam ngang -> goc hien tai la trim */
                AccelOffset_SetTrim(accel_avg_x, accel_avg_y);
                g_trim_capture_pending = 0U;
            }
            apply_angle_trim(sys);
#else
            /* Use accelerometer level as the physical reference, and align
             * both complementary-filter states to the same zeroed reference. */
            sys->state.euler_offset.x = -accel_avg_x;
            sys->state.euler_offset.y = -accel_avg_y;
            sys->state.euler.x = 0.0f;
            sys->state.euler.y = 0.0f;
#endif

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

            /* omega_body = gyro_filtered - raw gyro bias */
            sys->state.rate_offset.x = avg_p;
            sys->state.rate_offset.y = avg_q;
            sys->state.rate_offset.z = avg_r;

            /* Bias tinh vua do lai -> bias hoc online bat dau lai tu 0 */
            sys->estimator.phi.bias = 0.0f;
            sys->estimator.theta.bias = 0.0f;
            sys->estimator.psi.bias = 0.0f;

            sys->reset_calib.rate_active = 0U;
            sys->reset_calib.rate_count = 0U;
            sys->reset_calib.rate_sum_p = 0.0f;
            sys->reset_calib.rate_sum_q = 0.0f;
            sys->reset_calib.rate_sum_r = 0.0f;
        }
    }
}
