#include "controller_main.h"
#include "PWM/PWM.h"
#include "controller_scheduler.h"
#include "controller_scheduler_tasks.h"
#include "IMU/accel_offset.h"
#include "TOF/tof.h"

/* Cac tham so uoc luong goc (sigma trong so accel, nguong bay, settle, hoc
 * bias, deadband vong angle) nam trong FilterTuning_t (controller_main.h),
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
#define RESET_CALIB_SAMPLES 800U   // ~1s o 800Hz, giam nhieu khi uoc luong bias
#define PID_DERIVATIVE_CUTOFF_HZ 30.0f
#define PID_DERIVATIVE_OUTPUT_LIMIT_FRACTION 0.25f

/* Gioi han an toan cho tham so bo loc chinh tu PC.
 * Cutoff phai < Nyquist (gyro 800 Hz -> 400, accel 200 Hz -> 100). */
#define FILTER_GYRO_CUTOFF_MIN_HZ   5.0f
#define FILTER_GYRO_CUTOFF_MAX_HZ   300.0f
#define FILTER_ACCEL_CUTOFF_MIN_HZ  0.5f
#define FILTER_ACCEL_CUTOFF_MAX_HZ  80.0f
/* PC gui (1 - alpha) * 1e6 dang uint16 -> alpha >= 1 - 65535e-6 = 0.9345 */
#define FILTER_CF_ALPHA_MIN         0.94f
#define FILTER_CF_ALPHA_MAX         0.99999f

static FilterTuning_t g_filter_tuning = {
    .gyro_cutoff_hz  = FILTER_GYRO_CUTOFF_HZ_DEFAULT,
    .accel_cutoff_hz = FILTER_ACCEL_CUTOFF_HZ_DEFAULT,
    .cf_alpha_ground = FILTER_CF_ALPHA_GROUND_DEFAULT,
    .cf_alpha_flight = FILTER_CF_ALPHA_FLIGHT_DEFAULT,
    .accel_in_flight = FILTER_ACCEL_IN_FLIGHT_DEFAULT,
    .norm_sigma_m_s2      = ANGLE_EST_NORM_SIGMA_DEFAULT,
    .rate_sigma_rad_s     = ANGLE_EST_RATE_SIGMA_DEFAULT,
    .angle_sigma_rad      = ANGLE_EST_ANGLE_SIGMA_DEFAULT,
    .flight_thrust_ratio  = ANGLE_EST_FLIGHT_RATIO_DEFAULT,
    .thrust_az_comp       = ANGLE_EST_THRUST_AZ_COMP_DEFAULT,
    .settle_alpha         = ANGLE_EST_SETTLE_ALPHA_DEFAULT,
    .settle_done_err_rad  = ANGLE_EST_SETTLE_ERR_DEFAULT,
    .settle_done_ticks    = (uint16_t)(ANGLE_EST_SETTLE_DONE_MS_DEFAULT * ACCEL_UPDATE_HZ / 1000U),
    .settle_max_ticks     = (uint16_t)(ANGLE_EST_SETTLE_MAX_MS_DEFAULT * ACCEL_UPDATE_HZ / 1000U),
    .bias_enable          = ANGLE_EST_BIAS_ENABLE_DEFAULT,
    .bias_learn_in_flight = ANGLE_EST_BIAS_IN_FLIGHT_DEFAULT,
    .bias_ki_gain         = ANGLE_EST_BIAS_KI_GAIN_DEFAULT,
    .angle_deadband_rad   = ANGLE_EST_DEADBAND_DEFAULT,
    .temp_comp            = TEMP_COMP_ENABLE_DEFAULT,
};
static uint8_t g_filter_tuning_received = 0U;
static inline float clamp(float duty)
{
    return (duty < 0.0f) ? 0.0f : (duty > 1.0f) ? 1.0f : duty;
}

static inline float wrap_pi(float angle)
{
    /* inf / so qua lon: tru 2pi khong doi gia tri -> while chay mai (treo MCU).
     * NaN cung tra 0 de khong lan vao estimator / PID. */
    if (!(fabsf(angle) < 1000.0f))
        return 0.0f;
    while (angle > M_PI)  angle -= 2.0f * M_PI;
    while (angle < -M_PI) angle += 2.0f * M_PI;
    return angle;
}
/* ================= SAFETY UTILS ================= */

static inline float clampf(float x, float min, float max)
{
    if (x < min) return min;
    if (x > max) return max;
    return x;
}

/* dt do duoc (DroneState_t.dt_*) hoac dt danh dinh neu chua co (0 sau memset).
 * Pipeline da kep dt do duoc trong khoang hop ly. */
static inline float dt_or_nominal(float dt, float nominal)
{
    return (dt > 0.0f) ? dt : nominal;
}

static inline float safe_sqrtf(float x)
{
    if (x <= 0.0f)
        return 0.0f;
    return sqrtf(x);
}

static inline float safe_divf(float num, float den, float den_min)
{
    if (den < den_min)
        den = den_min;
    return num / den;
}
void ESC_Force(MotorCommand_t *u_esc) {
    u_esc->fl = 0.0f;
    u_esc->fr = 0.0f;
    u_esc->bl = 0.0f;
    u_esc->br = 0.0f;
}

/* =========================================================
 *                Convert
 * ========================================================= */
void Receiver_Mapping(DroneSensor_t *sensor, ControlSignals_t *signals, SystemMode_t mode) {
    float g = (sensor->imu.g_est > 0.1f) ? sensor->imu.g_est : GRAVITY;

    if (mode == SYSTEM_MODE_TEST) {
        float raw_thrust = sensor->ibus.channel[2];
        signals->thrust_sp = 0.0f;
        signals->thrust_manual = 0.0f;
        signals->throttle_stick = 0.0f;
        signals->angle_sp.roll = 0.0f;
        signals->angle_sp.pitch = 0.0f;
        signals->angle_sp.yaw = 0.0f;
        signals->rate_sp.p = 0.0f;
        signals->rate_sp.q = 0.0f;
        signals->rate_sp.r = 0.0f;
        Torque_PID_Reset(&signals->torque_pid);
        signals->u_esc.fl = raw_thrust;
        signals->u_esc.fr = raw_thrust;
        signals->u_esc.bl = raw_thrust;
        signals->u_esc.br = raw_thrust;
        return;
    }

    if (mode == SYSTEM_MODE_SAFETY) {
        signals->thrust_sp = 0.0f;
        signals->thrust_manual = 0.0f;
        signals->throttle_stick = 0.0f;
        signals->rate_sp.p = 0.0f;
        signals->rate_sp.q = 0.0f;
        signals->rate_sp.r = 0.0f;
    }
    if (mode == SYSTEM_MODE_IDLE ||
        mode == SYSTEM_MODE_FLIGHT) {
        signals->throttle_stick = sensor->ibus.channel[2];
        signals->thrust_manual = sensor->ibus.channel[2] * (DRONE_MASS * g) * 2.5f;
        /* Dang giu do cao: thrust_sp do AltHold_Update tinh, can ga chi dat toc do len/xuong */
        if (signals->alt_hold_active == 0U)
            signals->thrust_sp = signals->thrust_manual;
        /* can gat het (+-0.5) -> +-max_tilt_rad */
        const float max_tilt = Scheduler_GetFlightTuning()->max_tilt_rad;
        signals->angle_sp.roll = (sensor->ibus.channel[0]-0.5f) * 2.0f * max_tilt;   // Roll angle setpoint (rad)
        signals->angle_sp.pitch = -(sensor->ibus.channel[1]-0.5f) * 2.0f * max_tilt;   // Pitch angle setpoint (rad)
        signals->rate_sp.r = (sensor->ibus.channel[3]-0.5f) * 2 * M_PI/2;   // Yaw angle setpoint (rad)
    }

}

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
        const float ki = g_filter_tuning.bias_ki_gain * 0.25f * kp * kp;
        f->bias -= ki * w * e * dt_meas;
        f->bias = (f->bias >  CF_BIAS_MAX_RAD_S) ?  CF_BIAS_MAX_RAD_S :
                  (f->bias < -CF_BIAS_MAX_RAD_S) ? -CF_BIAS_MAX_RAD_S : f->bias;
    }

    return f->angle;
}

/* =========================================================
 *                PID INITIALIZATION
 * ========================================================= */
static void PID_Init(PID_t *pid, float kp, float ki, float kd,
                     float out_min, float out_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    pid->integrator = 0.0f;
    pid->prev_error = 0.0f;
    pid->prev_measurement = 0.0f;
    pid->filtered_derivative = 0.0f;
    pid->derivative_initialized = 0U;

    pid->out_min = out_min;
    pid->out_max = out_max;
}

/* =========================================================
 *                    PID UPDATE
 * ========================================================= */
static float PID_Update(PID_t *pid, float setpoint, float measurement, float dt,
                        uint8_t wrap_measurement)
{
    /* =============================
     * 1. Error
     * ============================= */
    float error = setpoint - measurement;

    /* =============================
     * 2. Proportional
     * ============================= */
    float P = pid->kp * error;

    /* =============================
     * 3. Integral (with anti-windup)
     * ============================= */
    pid->integrator += error * dt;

    float I = pid->ki * pid->integrator;

    /* Derivative on measurement avoids a kick when the setpoint changes. */
    if (pid->derivative_initialized == 0U)
    {
        pid->prev_measurement = measurement;
        pid->filtered_derivative = 0.0f;
        pid->derivative_initialized = 1U;
    }
    else
    {
        float measurement_delta = measurement - pid->prev_measurement;
        if (wrap_measurement != 0U)
            measurement_delta = wrap_pi(measurement_delta);

        const float derivative = -measurement_delta / dt;
        const float tau = 1.0f / (2.0f * M_PI * PID_DERIVATIVE_CUTOFF_HZ);
        const float alpha = dt / (tau + dt);

        pid->prev_measurement = measurement;
        pid->filtered_derivative += alpha * (derivative - pid->filtered_derivative);
    }

    float D = pid->kd * pid->filtered_derivative;
    const float d_limit = fminf(fabsf(pid->out_min), fabsf(pid->out_max)) *
                          PID_DERIVATIVE_OUTPUT_LIMIT_FRACTION;
    D = clampf(D, -d_limit, d_limit);

    /* =============================
     * 5. Raw output
     * ============================= */
    float output = P + I + D;

    /* =============================
     * 6. Saturation 
     * ============================= */
    if (output > pid->out_max)
    {
        output = pid->out_max;

        /* Prevent further windup */
        if (error > 0.0f)
            pid->integrator -= error * dt;
    }
    else if (output < pid->out_min)
    {
        output = pid->out_min;

        if (error < 0.0f)
            pid->integrator -= error * dt;
    }

    /* =============================
     * 7. Store previous error
     * ============================= */
    pid->prev_error = error;

    return output;
}

 /* =========================================================
  *                    PID INTEGRATOR RESET
  * ========================================================= */

static void PID_Reset(PID_t *pid)
{
    pid->integrator = 0.0f;
    pid->prev_error = 0.0f;
    pid->prev_measurement = 0.0f;
    pid->filtered_derivative = 0.0f;
    pid->derivative_initialized = 0U;
}
/* =========================================================
 *                LOW-PASS FILTER INITIALIZATION
 * ========================================================= */
/* Chi tinh lai he so, giu trang thai d1 de doi cutoff khi dang chay khong bi giat */
static void LPF_FirstOrder_SetCutoff(FirstOrderLPF_t *f, float cutoff_freq, float dt)
{
    float RC = 1.0f / (2.0f * M_PI * cutoff_freq);
    f->cutoff_freq = cutoff_freq;
    f->alpha = dt / (RC + dt);
    f->dt = dt;
}

static void LPF_FirstOrder_Init(FirstOrderLPF_t *f, float cutoff_freq, float dt)
{
    LPF_FirstOrder_SetCutoff(f, cutoff_freq, dt);
    f->d1 = 0.0f;
}

static float LPF_FirstOrder_Update(FirstOrderLPF_t *f, float input)
{
    f->d1 += f->alpha * (input - f->d1);
    return f->d1;
}

/* Chi tinh lai he so Butterworth, giu trang thai d1/d2 */
static void LPF_SecondOrder_SetCutoff(SecondOrderLPF_t *f, float cutoff_freq, float dt)
{
    float K = tanf(M_PI * cutoff_freq * dt);
    float norm = 1.0f / (1.0f + sqrtf(2.0f) * K + K*K);

    f->cutoff_freq = cutoff_freq;
    f->dt = dt;
    f->b0 = K*K * norm;
    f->b1 = 2.0f * f->b0;
    f->b2 = f->b0;

    f->a1 = 2.0f * (K*K - 1.0f) * norm;
    f->a2 = (1.0f - sqrtf(2.0f) * K + K*K) * norm;
}

static void LPF_SecondOrder_Init(SecondOrderLPF_t *f, float cutoff_freq, float dt)
{
    LPF_SecondOrder_SetCutoff(f, cutoff_freq, dt);
    f->d1 = 0;
    f->d2 = 0;
}

static float clamp_range_f(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static void Controller_ApplyFilterCoefficients(ControlSystem_t *sys)
{
    const float gyro_dt  = 1.0f / (float)GYRO_UPDATE_HZ;
    const float accel_dt = 1.0f / (float)ACCEL_UPDATE_HZ;

    LPF_SecondOrder_SetCutoff(&sys->gyro_lpf.p, g_filter_tuning.gyro_cutoff_hz, gyro_dt);
    LPF_SecondOrder_SetCutoff(&sys->gyro_lpf.q, g_filter_tuning.gyro_cutoff_hz, gyro_dt);
    LPF_SecondOrder_SetCutoff(&sys->gyro_lpf.r, g_filter_tuning.gyro_cutoff_hz, gyro_dt);

    LPF_FirstOrder_SetCutoff(&sys->accel_lpf.ax, g_filter_tuning.accel_cutoff_hz, accel_dt);
    LPF_FirstOrder_SetCutoff(&sys->accel_lpf.ay, g_filter_tuning.accel_cutoff_hz, accel_dt);
    LPF_FirstOrder_SetCutoff(&sys->accel_lpf.az, g_filter_tuning.accel_cutoff_hz, accel_dt);

    sys->estimator.phi.alpha   = g_filter_tuning.cf_alpha_ground;
    sys->estimator.theta.alpha = g_filter_tuning.cf_alpha_ground;
    sys->estimator.psi.alpha   = g_filter_tuning.cf_alpha_ground;
}

uint8_t Controller_SetFilterTuning(ControlSystem_t *sys, const FilterTuning_t *tuning)
{
    if ((sys == NULL) || (tuning == NULL))
        return 0U;

    FilterTuning_t t = *tuning;
    t.gyro_cutoff_hz  = clamp_range_f(t.gyro_cutoff_hz, FILTER_GYRO_CUTOFF_MIN_HZ, FILTER_GYRO_CUTOFF_MAX_HZ);
    t.accel_cutoff_hz = clamp_range_f(t.accel_cutoff_hz, FILTER_ACCEL_CUTOFF_MIN_HZ, FILTER_ACCEL_CUTOFF_MAX_HZ);
    t.cf_alpha_ground = clamp_range_f(t.cf_alpha_ground, FILTER_CF_ALPHA_MIN, FILTER_CF_ALPHA_MAX);
    t.cf_alpha_flight = clamp_range_f(t.cf_alpha_flight, FILTER_CF_ALPHA_MIN, FILTER_CF_ALPHA_MAX);
    /* Uoc luong goc: sigma > 0 (chia), alpha settle < 1 */
    const float deg = (float)M_PI / 180.0f;
    t.norm_sigma_m_s2     = clamp_range_f(t.norm_sigma_m_s2, 0.05f, 5.0f);
    t.rate_sigma_rad_s    = clamp_range_f(t.rate_sigma_rad_s, 5.0f * deg, 1000.0f * deg);
    t.angle_sigma_rad     = clamp_range_f(t.angle_sigma_rad, 1.0f * deg, 90.0f * deg);
    t.flight_thrust_ratio = clamp_range_f(t.flight_thrust_ratio, 0.1f, 1.2f);
    t.settle_alpha        = clamp_range_f(t.settle_alpha, 0.5f, 0.9999f);
    t.settle_done_err_rad = clamp_range_f(t.settle_done_err_rad, 0.1f * deg, 10.0f * deg);
    if (t.settle_done_ticks > (uint16_t)(5U * ACCEL_UPDATE_HZ))
        t.settle_done_ticks = (uint16_t)(5U * ACCEL_UPDATE_HZ);
    if (t.settle_max_ticks > (uint16_t)(10U * ACCEL_UPDATE_HZ))
        t.settle_max_ticks = (uint16_t)(10U * ACCEL_UPDATE_HZ);
    t.bias_ki_gain        = clamp_range_f(t.bias_ki_gain, 0.0f, 10.0f);
    t.angle_deadband_rad  = clamp_range_f(t.angle_deadband_rad, 0.0f, 5.0f * deg);

    g_filter_tuning = t;
    g_filter_tuning_received = 1U;
    Controller_ApplyFilterCoefficients(sys);
    if (t.bias_enable == 0U)
    {
        /* Tat hoc bias -> bo luon bias da hoc (khong de gia tri cu tru vao gyro) */
        sys->estimator.phi.bias = 0.0f;
        sys->estimator.theta.bias = 0.0f;
    }
    return 1U;
}

/* ---------------- Bu nhiet IMU ---------------- */
static float    g_tcomp_T = 0.0f;      /* nhiet do chip da loc [degC] */
static uint16_t g_tcomp_seq = 0U;      /* temp_seq lan cuoi da dung */
static uint8_t  g_tcomp_valid = 0U;

void Controller_ApplyTempComp(ControlSystem_t *sys, uint8_t imu_mode)
{
    IMU_Data_t *imu;
    float dT;

    if (sys == NULL)
        return;
    imu = &sys->sensor.imu;

    /* Cap nhat nhiet do khi imu.c doc duoc gia tri moi (~1.4 Hz) */
    if (imu->temp_seq != g_tcomp_seq)
    {
        const float T = imu->temp_c;
        g_tcomp_seq = imu->temp_seq;
        if ((T > TEMP_COMP_T_MIN_C) && (T < TEMP_COMP_T_MAX_C))
        {
            if (g_tcomp_valid == 0U)
            {
                g_tcomp_T = T;
                g_tcomp_valid = 1U;
            }
            else
            {
                g_tcomp_T += TEMP_COMP_T_LPF_K * (T - g_tcomp_T);
            }
        }
    }

    if ((g_filter_tuning.temp_comp == 0U) || (g_tcomp_valid == 0U))
        return;

    dT = g_tcomp_T - TEMP_COMP_T0_C;
    imu->gx -= TEMP_COMP_GX_RAD_S_PER_C * dT;
    imu->gy -= TEMP_COMP_GY_RAD_S_PER_C * dT;
    imu->gz -= TEMP_COMP_GZ_RAD_S_PER_C * dT;
    /* Accel chi doi o mau co accel moi (IMU_PopSample giu gia tri cu o mau
     * chi-gyro) -> bu moi mau se tru chong nhieu lan */
    if (imu_mode >= 1U)
    {
        imu->ax -= TEMP_COMP_AX_M_S2_PER_C * dT;
        imu->ay -= TEMP_COMP_AY_M_S2_PER_C * dT;
        imu->az -= TEMP_COMP_AZ_M_S2_PER_C * dT;
    }
}

float Controller_GetTempCompT(void)
{
    return (g_tcomp_valid != 0U) ? g_tcomp_T : NAN;
}

const FilterTuning_t *Controller_GetFilterTuning(void)
{
    return &g_filter_tuning;
}

uint8_t Controller_FilterTuningReceived(void)
{
    return g_filter_tuning_received;
}

/* ---------------- KF online ----------------
 * Mixer dung g_kf thay cho hang KF. Giu qua reset sensor, ve KF khi tat nguon. */
static float g_kf = KF;
static uint8_t g_kf_received = 0U;

uint8_t Controller_SetKF(float kf)
{
    if (!(kf >= KF_ONLINE_MIN) || !(kf <= KF_ONLINE_MAX))   /* chan ca NaN */
        return 0U;
    g_kf = kf;
    g_kf_received = 1U;
    return 1U;
}

float Controller_GetKF(void)
{
    return g_kf;
}

uint8_t Controller_KFReceived(void)
{
    return g_kf_received;
}

/* ---------------- Torque feedforward roll/pitch ----------------
 * Static de giu qua reset sensor (memset sys), ve 0 khi tat nguon. */
static float g_torque_ff_x = 0.0f;
static float g_torque_ff_y = 0.0f;

uint8_t Controller_SetTorqueFF(float tau_x, float tau_y)
{
    /* So sanh dang !(a <= b) de chan ca NaN */
    if (!(fabsf(tau_x) <= TORQUE_FF_MAX_NM) || !(fabsf(tau_y) <= TORQUE_FF_MAX_NM))
        return 0U;
    g_torque_ff_x = tau_x;
    g_torque_ff_y = tau_y;
    return 1U;
}

void Controller_ComputeTorqueTotal(ControlSystem_t *sys, float thrust)
{
    ControlSignals_t *sig = &sys->signals;
    float ratio = thrust / (DRONE_MASS * GRAVITY);
    ratio = clampf(ratio, 0.0f, TORQUE_FF_THRUST_RATIO_MAX);

    sig->torque_ff.tau_x = g_torque_ff_x * ratio;
    sig->torque_ff.tau_y = g_torque_ff_y * ratio;
    sig->torque_ff.tau_z = 0.0f;

    sig->torque_total.tau_x = sig->torque_pid.tau_x + sig->torque_ff.tau_x;
    sig->torque_total.tau_y = sig->torque_pid.tau_y + sig->torque_ff.tau_y;
    sig->torque_total.tau_z = sig->torque_pid.tau_z;
}

static float LPF_SecondOrder_Update(SecondOrderLPF_t *f, float input)
{
    float output = f->b0 * input + f->d1 ;

    f->d1 = f->b1 * input - f->a1 * output + f->d2;
    f->d2 = f->b2 * input - f->a2 * output ;

    return output;
}


/* =========================================================
 *                CONTROLLER INITIALIZATION
 * ========================================================= */
void Controller_Init(ControlSystem_t *sys)
{
    /* =====================================================
     * 0. Local Shortcuts (readability layer)
     * ===================================================== */
    AttitudeEstimator_t *est   = &sys->estimator;
    AngleController_t   *actrl = &sys->angle_ctrl;
    RateController_t    *rctrl = &sys->rate_ctrl;
    FeedForward_t       *ff    = &sys->feedforward;
    ControlSignals_t    *sig   = &sys->signals;
    Inertia_t           *J     = &sys->inertia;

    /* =====================================================
     * 1. ESTIMATOR LAYER
     * ===================================================== */
    const float gyro_dt    = 1.0f/800.0f;   // 800 Hz
    const float accele_dt  = 1.0f/200.0f;    // 200 Hz 
    const float mag_dt     = 1.0f/25.0f;     // 25 Hz 
    const float baro_dt    = 1.0f/50.0f;     // 50 Hz
    /* Dung tham so bo loc hien hanh (mac dinh hoac PC da gui) de giu qua reset sensor */
    const FilterTuning_t *ft = &g_filter_tuning;

    CF_Init(&est->phi,   ft->cf_alpha_ground, gyro_dt);
    CF_Init(&est->theta, ft->cf_alpha_ground, gyro_dt);
    CF_Init(&est->psi,   ft->cf_alpha_ground, gyro_dt);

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

    Read_Magnetic_Blocking(&sys->sensor.imu);
    sys->estimator.psi.angle = -atan2f(sys->sensor.imu.my, sys->sensor.imu.mx);
    sys->state.euler.z = sys->estimator.psi.angle;

    /* =====================================================
     * 2. ANGLE CONTROLLER (Outer Loop)
     * ===================================================== */
    PID_Init(&actrl->roll,  ROLL_KP, ROLL_KI, ROLL_KD,  -30.0f, 30.0f);
    PID_Init(&actrl->pitch, PITCH_KP, PITCH_KI, PITCH_KD,  -30.0f, 30.0f);
    PID_Init(&actrl->yaw,   YAW_KP, YAW_KI, YAW_KD, -30.0f, 30.0f);

    /* =====================================================
     * 3. RATE CONTROLLER (Inner Loop)
     * ===================================================== */
    PID_Init(&rctrl->p, P_KP,  P_KI,  P_KD,  -10.0f, 10.0f);
    PID_Init(&rctrl->q, Q_KP,  Q_KI,  Q_KD,  -10.0f, 10.0f);
    PID_Init(&rctrl->r, R_KP,  R_KI, R_KD, -10.0f, 10.0f);

    /* =====================================================
     * 4. INERTIA MODEL (Physical parameters)
     * ===================================================== */
    J->Jx = Jxx;
    J->Jy = Jyy;
    J->Jz = Jzz;

    /* =====================================================
     * 5. FEEDFORWARD TORQUE
     * ===================================================== */
    ff->tau_x = 0.0f;
    ff->tau_y = 0.0f;
    ff->tau_z = 0.0f;

    /* =====================================================
     * 6. CONTROL PIPELINE RESET
     * ===================================================== */

    /* --- Angle setpoints --- */
    sig->angle_sp.roll  = 0.0f;
    sig->angle_sp.pitch = 0.0f;
    sig->angle_sp.yaw   = 0.0f;

    /* --- Rate setpoints --- */
    sig->rate_sp.p = 0.0f;
    sig->rate_sp.q = 0.0f;
    sig->rate_sp.r = 0.0f;

    /* --- Torque values --- */
    sig->torque_pid.tau_x   = 0.0f;
    sig->torque_pid.tau_y   = 0.0f;
    sig->torque_pid.tau_z   = 0.0f;

    sig->torque_ff.tau_x    = 0.0f;
    sig->torque_ff.tau_y    = 0.0f;
    sig->torque_ff.tau_z    = 0.0f;

    sig->torque_total.tau_x = 0.0f;
    sig->torque_total.tau_y = 0.0f;
    sig->torque_total.tau_z = 0.0f;

    /* --- Thrust --- */
    sig->thrust_sp = 0.0f;
    sig->thrust_manual = 0.0f;
    sig->throttle_stick = 0.0f;
    sig->alt_hold_active = 0U;
    sig->position_sp.z = 0.0f;
    sig->velocity_sp.vz = 0.0f;

    /* --- Altitude estimator / hold --- */
    PID_Init(&sys->position_ctrl.z, ALT_POS_KP, 0.0f, 0.0f, -ALT_VZ_MAX, ALT_VZ_MAX);
    PID_Init(&sys->velocity_ctrl.vz, ALT_VEL_KP, ALT_VEL_KI, ALT_VEL_KD,
             -ALT_ACC_MAX, ALT_ACC_MAX);
    AltEst_Reset(&sys->alt_est);
    sys->alt_hold.engaged = 0U;
    sys->alt_hold.hover_thrust = 0.0f;
    sys->alt_hold.thrust_engage = 0.0f;
    sys->alt_hold.blend = 1.0f;
    sys->alt_hold.releasing = 0U;
    sys->alt_hold.release_t = 0.0f;
    sys->alt_hold.thrust_release = 0.0f;
    sys->alt_hold.stick_center = ALT_STICK_CENTER;

    /* --- Motor commands --- */
    sig->motor_desired.fl = 0.0f;
    sig->motor_desired.fr = 0.0f;
    sig->motor_desired.bl = 0.0f;
    sig->motor_desired.br = 0.0f;

    sig->u_esc.fl = 0.0f;
    sig->u_esc.fr = 0.0f;
    sig->u_esc.bl = 0.0f;
    sig->u_esc.br = 0.0f;

    /* --- Reset/Calibration state --- */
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

    /* Automatically level roll/pitch and calibrate gyro/accelerometer biases.
     * Each calibration uses 100 samples in the scheduler. */
    Controller_RequestAngleReset(sys);
    Controller_RequestRateReset(sys);
}

void Rate_PID_Reset(RateController_t *rctrl)
{
    PID_Reset(&rctrl->p);
    PID_Reset(&rctrl->q);
    PID_Reset(&rctrl->r);
}

/* =========================================================
 *              TORQUE RESET (Output Reset)
 * ========================================================= */
void Torque_PID_Reset(Torque_t *torque_pid)
{
    torque_pid->tau_x = 0.0f;
    torque_pid->tau_y = 0.0f;
    torque_pid->tau_z = 0.0f;
}

void Angle_PID_Reset(AngleController_t *actrl)
{
    PID_Reset(&actrl->roll);
    PID_Reset(&actrl->pitch);
    PID_Reset(&actrl->yaw);
}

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
        (g_filter_tuning.temp_comp != 0U) && (g_tcomp_valid == 0U))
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
        const FilterTuning_t *ft = &g_filter_tuning;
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

void Gyro_LPF(DroneSensor_t *sensor,DroneState_t *state, AttitudeEstimator_t *estimator,GyroLPF_t *gyro_lpf)
{
    /* =====================================================
     * 1. RAW GYRO
     * ===================================================== */
    
    float gx_raw = sensor->imu.gx;
    float gy_raw = sensor->imu.gy;
    float gz_raw = sensor->imu.gz;

    /* =====================================================
     * 2. LOW-PASS FILTER
     * ===================================================== */
    float gx_f = LPF_SecondOrder_Update(&gyro_lpf->p, gx_raw);
    float gy_f = LPF_SecondOrder_Update(&gyro_lpf->q, gy_raw);
    float gz_f = LPF_SecondOrder_Update(&gyro_lpf->r, gz_raw);

    state->omega_body.x = gx_f - state->rate_offset.x;
    state->omega_body.y = gy_f - state->rate_offset.y;
    state->omega_body.z = gz_f - state->rate_offset.z;
}

void Accel_LPF(DroneSensor_t *sensor,DroneState_t *state, AttitudeEstimator_t *estimator, AccelLPF_t *accel_lpf)
{
    /* =====================================================
     * 1. RAW ACCEL
     * ===================================================== */
    
     float ax = sensor->imu.ax;
     float ay = sensor->imu.ay;
     float az = sensor->imu.az;
    /* =====================================================
     * 2. LOW-PASS FILTER
     * ===================================================== */
    ax = LPF_FirstOrder_Update(&accel_lpf->ax, ax);
    ay = LPF_FirstOrder_Update(&accel_lpf->ay, ay);
    az = LPF_FirstOrder_Update(&accel_lpf->az, az);

    state->accel_body.x = ax - state->accel_offset.x;
    state->accel_body.y = ay - state->accel_offset.y;
    state->accel_body.z = az - state->accel_offset.z;

    /* propagate calibrated gravity estimate from sensor into state */
    state->gravity_est = (sensor->imu.g_est > 0.1f) ? sensor->imu.g_est : GRAVITY;

}

void Mag_LPF(DroneSensor_t *sensor,DroneState_t *state, AttitudeEstimator_t *estimator, MagLPF_t *mag_lpf)
{
    /* =====================================================
     * 1. RAW MAG
     * ===================================================== */

    float mx = sensor->imu.mx;
    float my = sensor->imu.my;
    float mz = sensor->imu.mz;

    /* =====================================================
     * 2. LOW-PASS FILTER
     * ===================================================== */
    mx = LPF_FirstOrder_Update(&mag_lpf->mx, mx);
    my = LPF_FirstOrder_Update(&mag_lpf->my, my);
    mz = LPF_FirstOrder_Update(&mag_lpf->mz, mz);

    state->mag.x = mx;
    state->mag.y = my;
    state->mag.z = mz;
}
void Barometer_LPF(DroneSensor_t *sensor,DroneState_t *state, AttitudeEstimator_t *estimator, FirstOrderLPF_t *baro_lpf)
{
    static uint16_t s_last_seq = 0U;
    /* Chi cap nhat LPF khi co mau baro moi (seq doi); lan doc gap mau cu thi giu nguyen */
    if (sensor->baro.seq == s_last_seq)
    {
        return;
    }
    s_last_seq = sensor->baro.seq;
    float alt_raw = sensor->baro.pressure;
    float alt_f = LPF_FirstOrder_Update(baro_lpf, alt_raw);
    state->baro_altitude = alt_f;
}

void Motor_Mixer(Torque_t *torque_total,
                 float thrust_sp,
                 MotorCommand_t *motor_desired)
{
    float arm_projection = ARM_LENGTH / sqrtf(2.0f);

    /* Base thrust → omega^2 */
    const float kf = g_kf;   /* KF online (Controller_SetKF), mac dinh = KF */
    float T  = thrust_sp / (4.0f * kf);

    /* Torque → omega^2 contribution */
    float Tx = torque_total->tau_x / (4.0f * arm_projection * kf);
    float Ty = torque_total->tau_y / (4.0f * arm_projection * kf);
    float Tz = torque_total->tau_z / (4.0f * KM);

    /* Compute omega^2 */
    float w2_fl = T + Tx + Ty + Tz;
    float w2_fr = T - Tx + Ty - Tz;
    float w2_bl = T + Tx - Ty - Tz;
    float w2_br = T - Tx - Ty + Tz;

    /* Safe sqrt */
    float w_fl = safe_sqrtf(w2_fl);
    float w_fr = safe_sqrtf(w2_fr);
    float w_bl = safe_sqrtf(w2_bl);
    float w_br = safe_sqrtf(w2_br);

    /* Saturation */
    motor_desired->fl = clampf(w_fl, W_MIN, W_MAX);
    motor_desired->fr = clampf(w_fr, W_MIN, W_MAX);
    motor_desired->bl = clampf(w_bl, W_MIN, W_MAX);
    motor_desired->br = clampf(w_br, W_MIN, W_MAX);
}

void Motor_Inverse_Model(MotorCommand_t *motor_desired,
                         MotorCommand_t *u_esc,
                         float Vbat)
{


    float u_fl = (A_COEFF * motor_desired->fl * motor_desired->fl
                 + B_COEFF * motor_desired->fl);

    float u_fr = (A_COEFF * motor_desired->fr * motor_desired->fr
                 + B_COEFF * motor_desired->fr);

    float u_bl = (A_COEFF * motor_desired->bl * motor_desired->bl
                 + B_COEFF * motor_desired->bl);

    float u_br = (A_COEFF * motor_desired->br * motor_desired->br
                 + B_COEFF * motor_desired->br);

    /* Safe division */
    u_esc->fl = safe_divf(u_fl, Vbat, VBAT_MIN);
    u_esc->fr = safe_divf(u_fr, Vbat, VBAT_MIN);
    u_esc->bl = safe_divf(u_bl, Vbat, VBAT_MIN);
    u_esc->br = safe_divf(u_br, Vbat, VBAT_MIN);

}

void ESC_Output(MotorCommand_t *u_esc) {

    // Clamp duty về [0,1]
    // Bảo vệ ESC và tránh overflow PWM
    float u_fl = clamp(u_esc->fl);
    float u_fr = clamp(u_esc->fr);
    float u_bl = clamp(u_esc->bl);
    float u_br = clamp(u_esc->br);

    // Mapping duty (0-1) sang giá trị CCR PWM
    uint16_t ccr_fl = (uint16_t)(u_fl * (CCR_MAX - CCR_MIN) + CCR_MIN);
    uint16_t ccr_fr = (uint16_t)(u_fr * (CCR_MAX - CCR_MIN) + CCR_MIN);
    uint16_t ccr_bl = (uint16_t)(u_bl * (CCR_MAX - CCR_MIN) + CCR_MIN);
    uint16_t ccr_br = (uint16_t)(u_br * (CCR_MAX - CCR_MIN) + CCR_MIN);

    // Xuất PWM cho 4 motor
    PWM_Motor_Write_All(ccr_fl, ccr_fr, ccr_bl, ccr_br);
}

void Controller_Rate_Loop(RateController_t *rctrl, DroneState_t *state, Torque_t *torque_pid, RateSetpoint_t *rate_sp) {
    const float dt = dt_or_nominal(state->dt_rate, 1.0f / (float)RATE_LOOP_HZ);

    torque_pid->tau_x = PID_Update(&rctrl->p, rate_sp->p, state->omega_body.x, dt, 0U);
    torque_pid->tau_y = PID_Update(&rctrl->q, rate_sp->q, state->omega_body.y, dt, 0U);
    torque_pid->tau_z = PID_Update(&rctrl->r, rate_sp->r, state->omega_body.z, dt, 0U);

}

void Controller_Angle_Loop(AngleController_t *actrl,DroneState_t *state,
                    AngleSetpoint_t *angle_sp,RateSetpoint_t *rate_sp){
    const float dt = dt_or_nominal(state->dt_angle, 1.0f / (float)ANGLE_LOOP_HZ);

    float err_roll  = angle_sp->roll  - state->euler.x;
    float err_pitch = angle_sp->pitch - state->euler.y;

    const float DB = g_filter_tuning.angle_deadband_rad;  /* chinh tu PC, mac dinh 0 */

    // ===== ROLL =====
    if (fabsf(err_roll) > DB)
    {
        rate_sp->p = PID_Update(&actrl->roll, angle_sp->roll, state->euler.x,
                                dt, 1U);
    }
    else
    {
        rate_sp->p = 0.0f;
        actrl->roll.integrator = 0.0f;
    }

    // ===== PITCH =====
    if (fabsf(err_pitch) > DB)
    {
        rate_sp->q = PID_Update(&actrl->pitch, angle_sp->pitch, state->euler.y,
                                dt, 1U);
    }
    else
    {
        rate_sp->q = 0.0f;
        actrl->pitch.integrator = 0.0f;
    }
}

/* =========================================================
 *                ALTITUDE ESTIMATOR
 *  Predict 100 Hz bang accel_world.z, sua bang TOF (5 Hz, tre ~0.1-0.2 s)
 *  hoac baro (du phong khi TOF mat/ngoai tam). Complementary bac 3:
 *    k1 = 3/tau, k2 = 3/tau^2, k3 = 1/tau^3  (3 cuc tai -1/tau)
 * ========================================================= */
void AltEst_Reset(AltitudeEstimator_t *e)
{
    if (e == NULL)
        return;

    e->h = 0.0f;
    e->v = 0.0f;
    e->accel_bias = 0.0f;
    e->initialized = 0U;
    e->valid = 0U;
    e->source = ALT_SRC_NONE;

    e->tof_last_seq = tof_sample_sequence;   /* bo qua mau cu tu truoc reset */
    e->tof_last_ms = 0U;
    e->tof_reject_count = 0U;
    e->tof_rejected = 0U;
    e->tof_rej_h = 0.0f;
    e->tof_rej_ms = 0U;
    e->tof_height = 0.0f;
    e->corr_err = 0.0f;
    e->corr_left_s = 0.0f;
    e->tof_rej_start_ms = 0U;
    e->tof_height_ms = 0U;
    e->reanchor_count = 0U;

    e->baro_height = 0.0f;
    e->baro_offset = 0.0f;
    e->baro_offset_valid = 0U;
    e->baro_ready_ticks = 0U;

    e->reset_delta = 0.0f;
}

static inline float baro_pressure_to_altitude(float pressure_pa)
{
    /* Cong thuc khi quyen chuan (ISA), du cho do cao tuong doi */
    return 44330.0f * (1.0f - powf(pressure_pa / 101325.0f, 0.1902949f));
}

static void alt_est_apply(AltitudeEstimator_t *e, float err, float tau, float dt_meas)
{
    const float k1 = 3.0f / tau;
    const float k2 = 3.0f / (tau * tau);
    const float k3 = 1.0f / (tau * tau * tau);

    e->h += k1 * err * dt_meas;
    e->v += k2 * err * dt_meas;
    /* accel doc cao (+bias) -> h vuot -> err < 0 -> bias tang */
    e->accel_bias -= k3 * err * dt_meas;
    e->accel_bias = clampf(e->accel_bias, -ALT_EST_BIAS_MAX, ALT_EST_BIAS_MAX);
}

/* Dat lai h theo phep do tin duoc (estimator da troi). Setpoint giu do cao dich cung
 * luong qua reset_delta -> vong do cao khong bi giat. */
static void alt_est_reanchor(AltitudeEstimator_t *e, float h_new, uint32_t now)
{
    const float jump = h_new - e->h;
    e->h = h_new;
    e->v = 0.0f;
    e->accel_bias = 0.0f;
    e->corr_left_s = 0.0f;
    e->baro_offset += jump;
    e->reset_delta += jump;
    e->tof_reject_count = 0U;
    e->tof_rejected = 0U;
    e->tof_last_ms = now;
    e->reanchor_count++;
}

static void alt_est_correct(AltitudeEstimator_t *e, float h_meas, float tau, float dt_meas)
{
    /* k1 * dt <= 1 de khong vot qua phep do */
    dt_meas = clampf(dt_meas, 0.0f, tau / 3.0f);
    alt_est_apply(e, h_meas - e->h, tau, dt_meas);
}

void AltEst_Update(ControlSystem_t *sys)
{
    AltitudeEstimator_t *e = &sys->alt_est;
    const float dt = dt_or_nominal(sys->state.dt_velocity, 1.0f / (float)VELOCITY_LOOP_HZ);
    const uint32_t now = HAL_GetTick();

    /* ---------- 1. Predict bang accel ---------- */
    if (e->initialized != 0U)
    {
        const float a = clampf(sys->state.accel_world.z, -ALT_EST_ACCEL_LIMIT,
                               ALT_EST_ACCEL_LIMIT) - e->accel_bias;
        e->h += e->v * dt + 0.5f * a * dt * dt;
        e->v += a * dt;

        /* Rai phan sua cua mau TOF cuoi deu theo thoi gian (tong luong sua nhu cu) */
        if (e->corr_left_s > 0.0f)
        {
            const float d = (e->corr_left_s < dt) ? e->corr_left_s : dt;
            alt_est_apply(e, e->corr_err, ALT_EST_TAU_TOF_S, d);
            e->corr_left_s -= d;
        }
    }

    /* ---------- 2. TOF (moi khi co mau moi) ----------
     * tof_sample_sequence: bit 15 = mau hop le, bit 0-14 doi moi lan do */
    const uint16_t seq = tof_sample_sequence;
    if (seq != e->tof_last_seq)
    {
        e->tof_last_seq = seq;

        /* Goc nghieng that (chua tru trim), giong tilt_compensated_thrust */
        const float c = cosf(sys->estimator.phi.angle) * cosf(sys->estimator.theta.angle);
        const long d_mm = sys->sensor.distance;

        if (((seq & 0x8000U) != 0U) && (tof_enabled != 0U) &&
            (d_mm >= ALT_TOF_MIN_MM) && (d_mm <= ALT_TOF_MAX_MM) &&
            (c >= ALT_TOF_MIN_COS))
        {
            const float h_tof = (float)d_mm * 0.001f * c;
            const float dt_meas = (e->tof_last_ms != 0U)
                ? (float)(now - e->tof_last_ms) * 0.001f : 0.0f;

            if (e->initialized == 0U)
            {
                e->h = h_tof;
                e->v = 0.0f;
                e->initialized = 1U;
                e->tof_last_ms = now;
                e->tof_rejected = 0U;
                e->corr_left_s = 0.0f;
            }
            else
            {
                /* Cong noi rong dan theo thoi gian tu mau tot cuoi (estimator chi chay
                 * bang accel trong luc do nen sai so tang dan) */
                const float since = (float)(now - e->tof_last_ms) * 0.001f;
                const float gate = ALT_TOF_GATE_M + ALT_TOF_GATE_GROW_M_S * since;

                if (fabsf(h_tof - e->h) <= gate)
                {
                    e->tof_reject_count = 0U;
                    e->tof_rejected = 0U;
                    /* Khong sua 1 cuc: rai deu trong khoang thoi gian toi mau sau
                     * (~dt_meas). Mau moi thay the phan con lai (sai so moi da gom no) */
                    e->corr_err = h_tof - e->h;
                    e->corr_left_s = clampf(dt_meas, 0.0f, ALT_EST_TAU_TOF_S / 3.0f);
                    e->tof_last_ms = now;
                }
                else
                {
                    /* Ngoai cong: gai, TOF do nham (tuong / vat khac), hoac doi dia hinh.
                     * Chi chap nhan muc moi khi cac mau bi loai lien tiep chuyen dong
                     * KHOP van toc uoc luong tu accel. TOF dung yen trong khi drone dang
                     * ha (loi 23/11) -> khong khop -> khong bao gio duoc nhan. */
                    if (e->tof_rejected == 0U)
                        e->tof_rej_start_ms = now;      /* bat dau chuoi bi loai */

                    uint8_t consistent = 0U;      /* doc TOF khop van toc accel */
                    uint8_t continuous = 0U;      /* 2 mau TOF lien mach voi nhau */
                    if ((e->tof_reject_count > 0U) && (e->tof_rej_ms != 0U))
                    {
                        const float dts = (float)(now - e->tof_rej_ms) * 0.001f;
                        if ((dts > 0.0f) && (dts < 0.5f))
                        {
                            const float slope = (h_tof - e->tof_rej_h) / dts;
                            consistent = (uint8_t)(fabsf(slope - e->v) <= ALT_TOF_SLOPE_TOL_M_S);
                            continuous = (uint8_t)(fabsf(h_tof - e->tof_rej_h) <= ALT_TOF_STEP_MAX_M);
                        }
                    }
                    e->tof_reject_count = (consistent != 0U)
                        ? (uint8_t)(e->tof_reject_count + 1U) : 1U;
                    e->tof_rej_h = h_tof;
                    e->tof_rej_ms = now;
                    e->tof_rejected = 1U;

                    if (e->tof_reject_count > ALT_TOF_JUMP_CONFIRM)
                    {
                        /* Muc moi khop chuyen dong: dich h, giu v (setpoint dich theo) */
                        const float jump = h_tof - e->h;
                        e->h += jump;
                        e->baro_offset += jump;
                        e->reset_delta += jump;
                        e->tof_reject_count = 0U;
                        e->tof_rejected = 0U;
                        e->corr_left_s = 0.0f;
                        e->tof_last_ms = now;
                    }
                    else if ((continuous != 0U) &&
                             ((now - e->tof_rej_start_ms) >= ALT_TOF_REANCHOR_MS))
                    {
                        /* TOF on dinh nhung bi loai qua lau: chinh v (tu accel) da troi
                         * nen kiem tra "khop van toc" khong bao gio dat -> neo lai */
                        alt_est_reanchor(e, h_tof, now);
                    }
                }
            }
            e->tof_height = h_tof;
            e->tof_height_ms = now;
        }
    }

    /* ---------- 2b. Kiem tra hop ly ----------
     * h duoi mat dat / |v| qua lon: estimator hong (accel lech, TOF bi loai lau).
     * Neo lai theo TOF moi (< 0.3 s) neu co, khong thi baro, khong thi bo khoi tao. */
    if ((e->initialized != 0U) &&
        ((e->h < ALT_EST_H_MIN_M) || (fabsf(e->v) > ALT_EST_V_MAX_M_S)))
    {
        if ((e->tof_height_ms != 0U) && ((now - e->tof_height_ms) <= 300U))
            alt_est_reanchor(e, e->tof_height, now);
        else if (e->baro_offset_valid != 0U)
            alt_est_reanchor(e, e->baro_height + e->baro_offset, now);
        else
        {
            e->initialized = 0U;          /* mau TOF / baro tiep theo khoi tao lai */
            e->reanchor_count++;
        }
    }

    const uint8_t tof_healthy = (e->initialized != 0U) && (e->tof_last_ms != 0U) &&
                                ((now - e->tof_last_ms) <= ALT_TOF_TIMEOUT_MS);

    /* ---------- 3. Baro ----------
     * state.baro_altitude dang chua AP SUAT da loc [Pa] (Barometer_LPF) */
    const float p = sys->state.baro_altitude;
    uint8_t baro_ready = 0U;
    if ((p > 30000.0f) && (p < 120000.0f))
    {
        if (e->baro_ready_ticks < ALT_BARO_READY_TICKS)
            e->baro_ready_ticks++;
        baro_ready = (e->baro_ready_ticks >= ALT_BARO_READY_TICKS);
        e->baro_height = baro_pressure_to_altitude(p);
    }
    else
    {
        e->baro_ready_ticks = 0U;
    }

    if (baro_ready != 0U)
    {
        if (e->initialized == 0U)
        {
            /* Chua co TOF: lay vi tri hien tai lam h = 0 */
            e->h = 0.0f;
            e->v = 0.0f;
            e->baro_offset = -e->baro_height;
            e->baro_offset_valid = 1U;
            e->initialized = 1U;
        }
        else if (tof_healthy != 0U)
        {
            /* TOF tot: bam offset baro de san sang du phong */
            const float off = e->h - e->baro_height;
            if (e->baro_offset_valid == 0U)
            {
                e->baro_offset = off;
                e->baro_offset_valid = 1U;
            }
            else
            {
                e->baro_offset += ALT_BARO_OFFSET_ALPHA * (off - e->baro_offset);
            }
        }
        else if (e->baro_offset_valid != 0U)
        {
            alt_est_correct(e, e->baro_height + e->baro_offset, ALT_EST_TAU_BARO_S, dt);
        }
    }

    /* ---------- 4. Trang thai ---------- */
    if (tof_healthy != 0U)
        e->source = ALT_SRC_TOF;
    else if ((baro_ready != 0U) && (e->baro_offset_valid != 0U))
        e->source = ALT_SRC_BARO;
    else
        e->source = ALT_SRC_NONE;

    e->valid = (uint8_t)((e->initialized != 0U) && (e->source != ALT_SRC_NONE));
}

/* =========================================================
 *                ALTITUDE HOLD
 *  z_sp --P--> vz_sp (+ feedforward can ga) --PI--> a_cmd
 *  thrust = hover_thrust * (1 + a_cmd / g)
 *  Can ga: giua (+-deadband) = giu, len/xuong = toc do leo/ha.
 * ========================================================= */
/* Tra quyen ve ga tay ngay */
static void alt_hold_release_now(ControlSystem_t *sys)
{
    sys->alt_hold.releasing = 0U;
    sys->signals.alt_hold_active = 0U;
    sys->signals.thrust_sp = sys->signals.thrust_manual;
}

static void alt_hold_disengage(ControlSystem_t *sys, uint8_t ramp)
{
    AltHold_t *ah = &sys->alt_hold;
    ah->engaged = 0U;
    sys->signals.velocity_sp.vz = 0.0f;
    PID_Reset(&sys->position_ctrl.z);
    PID_Reset(&sys->velocity_ctrl.vz);

    if (ramp != 0U)
    {
        /* Giu alt_hold_active = 1 de Receiver_Mapping khong ghi de thrust_sp;
         * AltHold_Update chuyen muot ve ga tay trong ALT_RELEASE_S */
        ah->releasing = 1U;
        ah->release_t = 0.0f;
        ah->thrust_release = sys->signals.thrust_sp;
        return;
    }
    alt_hold_release_now(sys);
}

void AltHold_Update(ControlSystem_t *sys, uint8_t allow, uint8_t airborne)
{
    AltHold_t *ah = &sys->alt_hold;
    AltitudeEstimator_t *e = &sys->alt_est;
    ControlSignals_t *sig = &sys->signals;

    const float dt = dt_or_nominal(sys->state.dt_velocity, 1.0f / (float)VELOCITY_LOOP_HZ);
    const float g = (sys->sensor.imu.g_est > 0.1f) ? sys->sensor.imu.g_est : GRAVITY;
    const float mg = DRONE_MASS * g;
    const float stick = sig->throttle_stick;
    const uint8_t stick_cut = (uint8_t)(stick <= ALT_STICK_CUT);

    uint8_t want = (uint8_t)((allow != 0U) && (e->valid != 0U) && (stick_cut == 0U));
    /* Chi BAT khi da cao hon ALT_ENGAGE_MIN_H_M (cat canh bang ga tay o FLIGHT);
     * da giu roi thi ha thap hon van giu (ha canh bang can ga) */
    if ((ah->engaged == 0U) && (e->h < ALT_ENGAGE_MIN_H_M))
        want = 0U;

    if (want == 0U)
    {
        if (ah->engaged != 0U)
            alt_hold_disengage(sys, (uint8_t)((airborne != 0U) && (stick_cut == 0U)));

        if (ah->releasing != 0U)
        {
            if ((airborne == 0U) || (stick_cut != 0U))
            {
                alt_hold_release_now(sys);   /* cham dat / SAFETY / keo ga sat day */
            }
            else
            {
                ah->release_t += dt;
                const float f = ah->release_t / ALT_RELEASE_S;
                if (f >= 1.0f)
                    alt_hold_release_now(sys);
                else
                    sig->thrust_sp = ah->thrust_release +
                                     f * (sig->thrust_manual - ah->thrust_release);
            }
        }
        return;
    }

    /* Dang chuyen ve ga tay ma lai du dieu kien: vao lai, tron tu thrust hien tai */
    ah->releasing = 0U;

    /* ---- Vao giu do cao ----
     * Luc day hover = m*g (KF da hieu chinh) thay vi luc day ga tay luc gat:
     * khong phu thuoc tay ga dang o dau. Chuyen muot tu ga tay trong ALT_ENGAGE_BLEND_S.
     * Setpoint dat truoc theo van toc de ham lai neu drone dang len / xuong. */
    if (ah->engaged == 0U)
    {
        ah->engaged = 1U;
        ah->stick_center = clampf(stick, ALT_STICK_CENTER_MIN, ALT_STICK_CENTER_MAX);
        sig->alt_hold_active = 1U;
        sig->position_sp.z = e->h + clampf(e->v * ALT_ENGAGE_LEAD_S,
                                           -ALT_ENGAGE_LEAD_MAX_M, ALT_ENGAGE_LEAD_MAX_M);
        e->reset_delta = 0.0f;
        ah->hover_thrust = mg;
        ah->thrust_engage = sig->thrust_sp;
        ah->blend = 0.0f;
        PID_Reset(&sys->position_ctrl.z);
        PID_Reset(&sys->velocity_ctrl.vz);
    }

    /* ---- Doi dia hinh: dich setpoint cung luong voi estimator ---- */
    sig->position_sp.z += e->reset_delta;
    e->reset_delta = 0.0f;

    /* ---- Can ga -> toc do leo/ha ---- */
    /* "Giua" = vi tri can ga luc vao giu do cao (chot o engage), khong phai 0.5 co
     * dinh: can de yen o muc hover ga tay (~0.39) -> giu, khong tut dan */
    const float center = ah->stick_center;
    const float s = stick - center;
    float vz_stick = 0.0f;
    if (s > ALT_STICK_DEADBAND)
        vz_stick = (s - ALT_STICK_DEADBAND) /
                   ((1.0f - center) - ALT_STICK_DEADBAND) * ALT_CLIMB_RATE_MAX;
    else if (s < -ALT_STICK_DEADBAND)
        vz_stick = (s + ALT_STICK_DEADBAND) /
                   (center - ALT_STICK_DEADBAND) * ALT_DESCEND_RATE_MAX;

    /* Setpoint chay theo can ga, bi "xich" quanh h de khong tich luy */
    sig->position_sp.z += vz_stick * dt;
    sig->position_sp.z = clampf(sig->position_sp.z,
                                e->h - ALT_SP_LEASH_M, e->h + ALT_SP_LEASH_M);

    /* ---- Vong do cao (P) + feedforward ---- */
    float vz_sp = PID_Update(&sys->position_ctrl.z, sig->position_sp.z, e->h, dt, 0U)
                  + vz_stick;
    vz_sp = clampf(vz_sp, -ALT_VZ_MAX, ALT_VZ_MAX);
    sig->velocity_sp.vz = vz_sp;

    /* ---- Vong van toc (PI) -> gia toc -> luc day ---- */
    const float a_cmd = PID_Update(&sys->velocity_ctrl.vz, vz_sp, e->v, dt, 0U);

    float thrust = ah->hover_thrust * (1.0f + a_cmd / g);
    thrust = clampf(thrust, ALT_THRUST_MIN_RATIO * mg, ALT_THRUST_MAX_RATIO * mg);
    if (ah->blend < 1.0f)
    {
        ah->blend += dt / ALT_ENGAGE_BLEND_S;
        if (ah->blend > 1.0f)
            ah->blend = 1.0f;
        thrust = ah->thrust_engage + ah->blend * (thrust - ah->thrust_engage);
    }
    sig->thrust_sp = thrust;
}