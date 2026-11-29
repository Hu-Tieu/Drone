/* =====================================================================
 * filter_params.c - tham so bo loc / uoc luong goc (chinh tu PC)
 *   Vao     : goi RX_FILTER_TUNING_MAGIC tu rf24.c (Controller_SetFilterTuning)
 *   Ra      : cutoff LPF gyro/accel, alpha CF, trong so accel, bias, deadband
 *   Dung boi: 1_Estimation (attitude, calibration), 3_Control/angle_controller.c
 *   Ghi chu : giu qua reset sensor, ve mac dinh khi tat nguon
 * ===================================================================== */
#include "Config/filter_params.h"
#include "flight_system.h"
#include "Lib/lowpass_filter.h"
#include "Lib/math_utils.h"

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

const FilterTuning_t *Controller_GetFilterTuning(void)
{
    return &g_filter_tuning;
}

uint8_t Controller_FilterTuningReceived(void)
{
    return g_filter_tuning_received;
}
