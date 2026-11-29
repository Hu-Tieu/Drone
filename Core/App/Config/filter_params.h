#ifndef APP_CONFIG_FILTER_PARAMS_H_
#define APP_CONFIG_FILTER_PARAMS_H_

#include "flight_types.h"

typedef struct {
    float gyro_cutoff_hz;
    float accel_cutoff_hz;
    float cf_alpha_ground;
    float cf_alpha_flight;
    uint8_t accel_in_flight;

    /* ============================================================
     * Uoc luong goc (Estimator_Angle), chinh online cung goi 'LF'
     * ============================================================ */
    float norm_sigma_m_s2;
    float rate_sigma_rad_s;
    float angle_sigma_rad;
    float flight_thrust_ratio;
    uint8_t thrust_az_comp;
    float settle_alpha;
    float settle_done_err_rad;
    uint16_t settle_done_ticks;
    uint16_t settle_max_ticks;
    uint8_t bias_enable;
    uint8_t bias_learn_in_flight;
    float bias_ki_gain;
    float angle_deadband_rad;
    uint8_t temp_comp;
} FilterTuning_t;

#define FILTER_FLAG_ACCEL_IN_FLIGHT     0x0001U
#define FILTER_ACCEL_IN_FLIGHT_DEFAULT  0U

#define FILTER_EXT_MARKER               0x4145U
#define FILTER_EXT_FLAG_BIAS_ENABLE     0x0001U
#define FILTER_EXT_FLAG_BIAS_IN_FLIGHT  0x0002U
#define FILTER_EXT_FLAG_THRUST_AZ_COMP  0x0004U
#define FILTER_EXT_FLAG_TEMP_COMP       0x0008U

#define ANGLE_EST_NORM_SIGMA_DEFAULT        0.5f
#define ANGLE_EST_RATE_SIGMA_DEFAULT        1.0f
#define ANGLE_EST_ANGLE_SIGMA_DEFAULT       (10.0f * (float)M_PI / 180.0f)
#define ANGLE_EST_FLIGHT_RATIO_DEFAULT      0.5f
#define ANGLE_EST_THRUST_AZ_COMP_DEFAULT    1U
#define ANGLE_EST_SETTLE_ALPHA_DEFAULT      0.95f
#define ANGLE_EST_SETTLE_ERR_DEFAULT        (1.0f * (float)M_PI / 180.0f)
#define ANGLE_EST_SETTLE_DONE_MS_DEFAULT    250U
#define ANGLE_EST_SETTLE_MAX_MS_DEFAULT     2000U
#define ANGLE_EST_BIAS_ENABLE_DEFAULT       0U
#define ANGLE_EST_BIAS_IN_FLIGHT_DEFAULT    0U
#define ANGLE_EST_BIAS_KI_GAIN_DEFAULT      1.0f
#define ANGLE_EST_DEADBAND_DEFAULT          0.0f

#define FILTER_GYRO_CUTOFF_HZ_DEFAULT   30.0f
#define FILTER_ACCEL_CUTOFF_HZ_DEFAULT  5.0f
#define FILTER_CF_ALPHA_GROUND_DEFAULT  0.9975f
#define FILTER_CF_ALPHA_FLIGHT_DEFAULT  0.99975f

uint8_t Controller_SetFilterTuning(ControlSystem_t *sys, const FilterTuning_t *tuning);
const FilterTuning_t *Controller_GetFilterTuning(void);
uint8_t Controller_FilterTuningReceived(void);

#endif
