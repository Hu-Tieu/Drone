/* =====================================================================
 * attitude_estimator.c - uoc luong roll/pitch/yaw
 *   Tan so  : predict 800 Hz (gyro), correct 200 Hz (accel), yaw 25 Hz (mag)
 *   Vao     : state.omega_body, accel_body, mag (sensor_prefilter)
 *   Ra      : state.euler, estimator.phi/theta/psi; Convert_BodyToWorld -> state.accel_world
 *   Goi boi : 6_Runtime/task_table.c -> gyro_process_sample
 * ===================================================================== */
#include "1_Estimation/attitude_estimator.h"
#include "Config/vehicle_params.h"
#include "Config/filter_params.h"
#include "Lib/math_utils.h"
#include "6_Runtime/scheduler.h"

/* Cac tham so uoc luong goc (sigma trong so accel, nguong bay, settle, hoc
 * bias, deadband vong angle) nam trong FilterTuning_t (Config/filter_params.h),
 * mac dinh ANGLE_EST_*_DEFAULT, chinh online tu PC cung goi 'LF'.
 *
 * ---- Trong so tin cay accel (alpha mem), w = w_norm * w_rate * w_angle ----
 * w_norm : |‖a‖ - g| (dang tang toc / rung). sigma 0.5 -> o 1.0 m/s^2 w = 0.018
 * w_rate : |omega| lon -> goc accel tre do LPF accel -> tin it lai
 * w_angle: |goc accel - goc gyro| lon -> accel dang sai (chi ap khi bay;
 *          tren dat accel tin duoc nen bo de goc luon hoi phuc duoc)
 *
 * ---- Hoc bias gyro online (thanh phan I cua CF) ----
 * Ki = gain * (kp/2)^2, kp = (1-alpha)/dt_acc. Alpha ground 0.9975 -> hoi tu
 * ~15-20 s. Khi bay accel luon keo goc ve 0 nen KHONG nen hoc bias luc bay. */
#define CF_BIAS_LEARN_MIN_WEIGHT     0.5f     /* chi hoc khi accel dang tin */
#define CF_BIAS_MAX_RAD_S            (5.0f * (float)M_PI / 180.0f)
/* Chi hoc bias khi drone DUNG YEN: w >= 0.5 van cho hoc khi dang cam/xoay
 * drone toi ~48 deg/s -> sai pha LPF accel (3 Hz) vs gyro bi tich phan thanh
 * bias lon. Rate da tru bias hoc + |a| sat g moi duoc coi la dung yen. */
#define CF_BIAS_LEARN_MAX_RATE_RAD_S (8.0f * (float)M_PI / 180.0f)
#define CF_BIAS_LEARN_MAX_NORM_ERR   0.3f     /* [m/s^2] */
/* Sai so goc lon = goc da troi (vd sau khi bay), KHONG phai bias gyro: bias
 * that b chi tao e = b/kp (kp ~1/s -> 1 deg/s ~ 1 deg). Khong tich phan e lon. */
#define CF_BIAS_LEARN_MAX_ERR_RAD    (3.0f * (float)M_PI / 180.0f)

/* ---- Settle sau khi tiep dat (tham so trong FilterTuning_t) ----
 * Luc bay goc troi vai do (accel khong do duoc nghieng khi hover). Sau tiep
 * dat: dung yen -> alpha nhanh (0.95 -> kp = 10/s, goc ve accel ~0.1 s),
 * KHONG hoc bias; xong khi |e| < nguong lien tuc settle_done (toi da settle_max). */

void CF_Init(ComplementaryFilter_t *f, float alpha, float T)
{
    f->alpha = alpha;
    f->dt = T;
    f->angle = 0.0f;
    f->bias = 0.0f;
    f->accel_weight = 0.0f;
}

/* dt = thoi gian that tu mau gyro truoc (mat mau -> dt lon hon f->dt danh dinh) */
static float CF_Predict(ComplementaryFilter_t *f, float gyro_rate, float dt)
{
    f->angle += (gyro_rate - f->bias) * dt;
    return f->angle;
}

static float CF_CorrectWithAlpha(ComplementaryFilter_t *f, float acc_angle, float alpha)
{
    float error = wrap_pi(acc_angle - f->angle);

    f->angle += (1-alpha) * error;
    f->angle = wrap_pi(f->angle);

    return f->angle;
}

static float CF_Correct(ComplementaryFilter_t *f, float acc_angle)
{
    return CF_CorrectWithAlpha(f, acc_angle, f->alpha);
}

/* Trong so Gauss: 1 khi x = 0, giam mem ve 0 khi |x| >> sigma */
static inline float soft_weight(float x, float sigma)
{
    const float r = x / sigma;
    return expf(-r * r);
}

/* Correct kieu Mahony PI:
 *   e     = acc_angle - angle
 *   angle += (1 - alpha) * w * e                (P: keo goc ve accel)
 *   bias  -= Ki * w * e * dt_acc                (I: hoc bias gyro)
 * kp = (1 - alpha) / dt_acc [1/s]; Ki = bias_ki_gain * (kp/2)^2 -> vong
 * goc-bias tat dan toi han (zeta = 1) khi gain = 1. Ki tu thay doi theo alpha
 * (ground/flight, chinh tu PC) nen khong can them tham so rieng.
 * w = trong so tin cay accel [0..1] (thay cho gate cat cung).
 * dt_acc = chu ky accel danh dinh (alpha duoc tune theo no), dt_meas = thoi gian
 * that tu mau accel truoc: buoc P = kp * dt_meas (= (1 - alpha) khi khong mat mau). */
static float CF_CorrectSoft(ComplementaryFilter_t *f, float acc_angle, float alpha,
                            float w, float dt_acc, float dt_meas, uint8_t learn_bias)
{
    const float e  = wrap_pi(acc_angle - f->angle);
    const float kp = (1.0f - alpha) / dt_acc;
    const float p_step = clampf(kp * dt_meas, 0.0f, 1.0f);

    f->accel_weight = w;
    f->angle = wrap_pi(f->angle + p_step * w * e);

    if (learn_bias && (w >= CF_BIAS_LEARN_MIN_WEIGHT))
    {
        const float ki = Controller_GetFilterTuning()->bias_ki_gain * 0.25f * kp * kp;
        f->bias -= ki * w * e * dt_meas;
        f->bias = (f->bias >  CF_BIAS_MAX_RAD_S) ?  CF_BIAS_MAX_RAD_S :
                  (f->bias < -CF_BIAS_MAX_RAD_S) ? -CF_BIAS_MAX_RAD_S : f->bias;
    }

    return f->angle;
}

void Estimator_Angle(DroneState_t *state, AttitudeEstimator_t *estimator,uint8_t TYPE)
{
    /* =====================================================
     * 0. ROLL & PITCH FROM GYRO
     * ===================================================== */
    if (TYPE == GYRO_ANGLE)
    {
        float p = state->omega_body.x;
        float q = state->omega_body.y;
        float r = state->omega_body.z;

        /* Use raw estimator states here (before display/control offsets)
         * to avoid feeding offset back into kinematic prediction. */
        float phi   = estimator->phi.angle;
        float theta = estimator->theta.angle;

        float phi_dot   = p + q*sinf(phi)*tanf(theta) + r*cosf(phi)*tanf(theta);
        float theta_dot = q*cosf(phi) - r*sinf(phi);
        float psi_dot   = (q*sinf(phi) + r*cosf(phi)) / cosf(theta);

        const float dt = dt_or_nominal(state->dt_gyro, 1.0f / (float)GYRO_UPDATE_HZ);
        state->euler.x = CF_Predict(&estimator->phi, phi_dot, dt);
        state->euler.y = CF_Predict(&estimator->theta, theta_dot, dt);
        state->euler.z = wrap_pi(CF_Predict(&estimator->psi, psi_dot, dt));

        state->euler.x = wrap_pi(state->euler.x + state->euler_offset.x);
        state->euler.y = wrap_pi(state->euler.y + state->euler_offset.y);

        return;
    }
    
    else if (TYPE == ACCEL_ANGLE)
    {
        float ax = state->accel_body.x;
        float ay = state->accel_body.y;
        float az = state->accel_body.z;
        const FilterTuning_t *ft = Controller_GetFilterTuning();
        float thrust = state->total_thrust;
        if ((ft->thrust_az_comp != 0U) && ((thrust - DRONE_MASS * GRAVITY)/DRONE_MASS > 0.0f))
        {
            az -= (thrust - DRONE_MASS * GRAVITY) / DRONE_MASS;  // compensate for thrust in Z direction
        }

        const uint8_t in_flight =
            (thrust > ft->flight_thrust_ratio * DRONE_MASS * GRAVITY);
        const float accel_norm = sqrtf(ax*ax + ay*ay + az*az);
        const float g_ref = (state->gravity_est > 0.1f) ? state->gravity_est : GRAVITY;
        const float dt_acc = 1.0f / (float)ACCEL_UPDATE_HZ;
        const float dt_acc_meas = dt_or_nominal(state->dt_accel, dt_acc);

        /* Goc tu accel */
        const float phi_acc   = atan2f(ay, az);
        const float theta_acc = atan2f(-ax, sqrtf(ay*ay + az*az));

        /* Trong so chung: do lon accel + toc do quay (omega da tru bias tinh) */
        const float p = state->omega_body.x;
        const float q = state->omega_body.y;
        const float r = state->omega_body.z;
        const float w_common =
            soft_weight(accel_norm - g_ref, ft->norm_sigma_m_s2) *
            soft_weight(sqrtf(p*p + q*q + r*r), ft->rate_sigma_rad_s);

        /* Trong so rieng tung truc: lech goc accel - goc gyro (chi khi bay) */
        float w_phi = w_common;
        float w_theta = w_common;
        if (in_flight && (ft->accel_in_flight == 0U))
        {
            /* Bay chi bang gyro (chinh tu PC). Truoc day w ~ 0 khi bay chi do
             * tinh co: bu z dung thrust lenh (KF sai) -> |a| lech g. */
            w_phi = 0.0f;
            w_theta = 0.0f;
        }
        else if (in_flight)
        {
            w_phi   *= soft_weight(wrap_pi(phi_acc - estimator->phi.angle), ft->angle_sigma_rad);
            w_theta *= soft_weight(wrap_pi(theta_acc - estimator->theta.angle), ft->angle_sigma_rad);
        }

        /* Tat hoc bias (chinh tu PC): bias = 0, gyro chi tru offset tinh luc reset */
        if (ft->bias_enable == 0U)
        {
            estimator->phi.bias = 0.0f;
            estimator->theta.bias = 0.0f;
        }

        const float p_c = p - estimator->phi.bias;
        const float q_c = q - estimator->theta.bias;
        const uint8_t stationary =
            (fabsf(accel_norm - g_ref) < CF_BIAS_LEARN_MAX_NORM_ERR) &&
            (sqrtf(p_c*p_c + q_c*q_c + r*r) < CF_BIAS_LEARN_MAX_RATE_RAD_S);
        const float e_phi   = wrap_pi(phi_acc - estimator->phi.angle);
        const float e_theta = wrap_pi(theta_acc - estimator->theta.angle);

        /* Bay -> dat: bat dau settle */
        if (in_flight)
        {
            estimator->was_in_flight = 1U;
            estimator->settle_active = 0U;
        }
        else if (estimator->was_in_flight)
        {
            estimator->was_in_flight = 0U;
            estimator->settle_active = 1U;
            estimator->settle_ticks = 0U;
            estimator->settle_ok_ticks = 0U;
        }

        uint8_t settling = 0U;
        if ((in_flight == 0U) && (estimator->settle_active != 0U))
        {
            settling = 1U;
            if (stationary && (fabsf(e_phi) < ft->settle_done_err_rad) &&
                (fabsf(e_theta) < ft->settle_done_err_rad))
                estimator->settle_ok_ticks++;
            else
                estimator->settle_ok_ticks = 0U;

            if ((estimator->settle_ok_ticks >= ft->settle_done_ticks) ||
                (++estimator->settle_ticks >= ft->settle_max_ticks))
                estimator->settle_active = 0U;
        }

        /* Settle chi dung alpha nhanh khi dung yen (dang nay/rung thi accel sai) */
        const float alpha_ground_phi   = (settling && stationary) ? ft->settle_alpha : estimator->phi.alpha;
        const float alpha_ground_theta = (settling && stationary) ? ft->settle_alpha : estimator->theta.alpha;
        const float alpha_phi   = in_flight ? ft->cf_alpha_flight : alpha_ground_phi;
        const float alpha_theta = in_flight ? ft->cf_alpha_flight : alpha_ground_theta;

        const uint8_t learn_bias = (ft->bias_enable != 0U) && stationary && (settling == 0U) &&
            ((in_flight == 0U) || (ft->bias_learn_in_flight != 0U));
        const uint8_t learn_phi   = learn_bias && (fabsf(e_phi)   < CF_BIAS_LEARN_MAX_ERR_RAD);
        const uint8_t learn_theta = learn_bias && (fabsf(e_theta) < CF_BIAS_LEARN_MAX_ERR_RAD);

        const float phi   = CF_CorrectSoft(&estimator->phi, phi_acc, alpha_phi,
                                           w_phi, dt_acc, dt_acc_meas, learn_phi);
        const float theta = CF_CorrectSoft(&estimator->theta, theta_acc, alpha_theta,
                                           w_theta, dt_acc, dt_acc_meas, learn_theta);

        state->euler.x = wrap_pi(phi + state->euler_offset.x);
        state->euler.y = wrap_pi(theta + state->euler_offset.y);
        return;
    }
    else if (TYPE == MAG_ANGLE)
    {
        float mx = state->mag.x;
        float my = state->mag.y;
        float mz = state->mag.z;

        float phi  = state->euler.x;
        float theta = state->euler.y;

        /* Quay vector tu truong ve mat phang ngang (FRD, Euler ZYX):
         * B_h = Ry(theta) * Rx(phi) * B_body. Cong thuc cu thieu cac so hang
         * chua phi trong mx_h va tron so hang trong my_h -> sai yaw ~7.5 deg
         * khi nghieng 20 deg, ~17 deg khi 30 deg (dung khi nam phang). */
        const float sphi = sinf(phi);
        const float cphi = cosf(phi);
        const float sth  = sinf(theta);
        const float cth  = cosf(theta);
        float mx_h = mx * cth + my * sphi * sth + mz * cphi * sth;
        float my_h = my * cphi - mz * sphi;

        float psi_mag = -atan2f(my_h, mx_h);

        state->euler.z = CF_Correct(&estimator->psi, psi_mag);
    }

}
void Convert_BodyToWorld(DroneState_t *state)
{
    /* =====================================================
     * 1. ROTATION MATRIX (Body → World)
     * ===================================================== */

    float phi   = state->euler.x;
    float theta = state->euler.y;
    float gamma = state->euler.z;

    float cphi = cosf(phi);
    float sphi = sinf(phi);

    float stheta = sinf(theta);

    float cgamma = cosf(gamma);
    float sgamma = sinf(gamma);

    float R[9];

    R[0] = cosf(theta) * cosf(gamma);
    R[1] = sphi * stheta * cgamma - cphi * sgamma;
    R[2] = cphi * stheta * cgamma + sphi * sgamma;

    R[3] = cosf(theta) * sgamma;
    R[4] = sphi * stheta * sgamma + cphi * cgamma;
    R[5] = cphi * stheta * sgamma - sphi * cgamma;

    R[6] = -stheta;
    R[7] = sphi * cosf(theta);
    R[8] = cphi * cosf(theta);

    /* =====================================================
     * 2. WORLD ACCELERATION
     * ===================================================== */

    float ax = state->accel_body.x;
    float ay = state->accel_body.y;
    float az = state->accel_body.z;

    float ax_w = R[0]*ax + R[1]*ay + R[2]*az;
    float ay_w = R[3]*ax + R[4]*ay + R[5]*az;
    float az_w = R[6]*ax + R[7]*ay + R[8]*az;

    // NED frame (+Z down)
    /* gravity compensation: use estimated gravity in state when available */
    float g_comp = (state->gravity_est > 0.1f) ? state->gravity_est : GRAVITY;
    az_w -= g_comp;  // GRAVITY COMPENSATION

    state->accel_world.x = ax_w;
    state->accel_world.y = ay_w;
    state->accel_world.z = az_w;
}
