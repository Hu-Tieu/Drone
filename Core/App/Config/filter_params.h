#ifndef APP_CONFIG_FILTER_PARAMS_H_
#define APP_CONFIG_FILTER_PARAMS_H_

/* Tham so bo loc + uoc luong goc chinh online tu PC (goi 'LF'). */
#include "flight_types.h"

/* Tham so bo loc chinh online tu PC (RX_FILTER_TUNING_MAGIC). Giu qua reset
 * sensor (Controller_Init dung lai), ve mac dinh khi tat nguon. */
typedef struct {
    float gyro_cutoff_hz;    /* LPF bac 2 gyro, chay GYRO_UPDATE_HZ */
    float accel_cutoff_hz;   /* LPF bac 1 accel, chay ACCEL_UPDATE_HZ */
    float cf_alpha_ground;   /* complementary filter khi tren dat */
    float cf_alpha_flight;   /* complementary filter khi bay */
    /* 0 = khi bay chi dung gyro (w accel = 0), 1 = dung accel voi cf_alpha_flight.
     * Hover: accel do luc day doc truc body -> khong thay nghieng that. */
    uint8_t accel_in_flight;

    /* ---- Uoc luong goc (Estimator_Angle), chinh online cung goi 'LF' ----
     * Trong so tin accel w = w_norm * w_rate (* w_angle khi bay), Gauss mem */
    float norm_sigma_m_s2;      /* w_norm : sigma cua | |a| - g | */
    float rate_sigma_rad_s;     /* w_rate : sigma cua |omega| */
    float angle_sigma_rad;      /* w_angle: sigma cua |goc accel - goc CF| (khi bay) */
    float flight_thrust_ratio;  /* thrust > ratio * m g -> CF coi la dang bay */
    uint8_t thrust_az_comp;     /* 1 = tru (T - mg)/m khoi az khi T > mg */
    /* Settle sau tiep dat: alpha nhanh keo goc ve accel */
    float settle_alpha;
    float settle_done_err_rad;  /* |e| < nguong lien tuc settle_done_ticks -> xong */
    uint16_t settle_done_ticks; /* don vi: lan correct accel (ACCEL_UPDATE_HZ) */
    uint16_t settle_max_ticks;  /* 0 = tat settle */
    /* Hoc bias gyro online (thanh phan I cua CF) */
    uint8_t bias_enable;        /* 0 = tat han, bias giu = 0 */
    uint8_t bias_learn_in_flight;
    float bias_ki_gain;         /* Ki = gain * (kp/2)^2 */
    /* Vong angle: |sai so| <= deadband -> rate_sp = 0, xoa I */
    float angle_deadband_rad;
    /* 1 = bu nhiet gyro/accel theo nhiet do chip BMX160 (TEMP_COMP_*) */
    uint8_t temp_comp;
} FilterTuning_t;

/* values[5] cua goi RX_FILTER_TUNING_MAGIC */
#define FILTER_FLAG_ACCEL_IN_FLIGHT     0x0001U
#define FILTER_ACCEL_IN_FLIGHT_DEFAULT  0U

/* values[6] = FILTER_EXT_MARKER -> values[7..17] la tham so uoc luong goc
 * (rf24.h). PC cu khong gui marker -> giu nguyen gia tri hien tai. */
#define FILTER_EXT_MARKER               0x4145U   /* 'AE' */
/* values[15] (flags uoc luong goc) */
#define FILTER_EXT_FLAG_BIAS_ENABLE     0x0001U
#define FILTER_EXT_FLAG_BIAS_IN_FLIGHT  0x0002U
#define FILTER_EXT_FLAG_THRUST_AZ_COMP  0x0004U
#define FILTER_EXT_FLAG_TEMP_COMP       0x0008U

/* Mac dinh uoc luong goc (= gia tri hang so truoc day, rieng bias: TAT) */
#define ANGLE_EST_NORM_SIGMA_DEFAULT        0.5f    /* m/s^2 */
#define ANGLE_EST_RATE_SIGMA_DEFAULT        1.0f    /* rad/s (~57 deg/s) */
#define ANGLE_EST_ANGLE_SIGMA_DEFAULT       (10.0f * (float)M_PI / 180.0f)
#define ANGLE_EST_FLIGHT_RATIO_DEFAULT      0.5f
#define ANGLE_EST_THRUST_AZ_COMP_DEFAULT    1U
#define ANGLE_EST_SETTLE_ALPHA_DEFAULT      0.95f
#define ANGLE_EST_SETTLE_ERR_DEFAULT        (1.0f * (float)M_PI / 180.0f)
#define ANGLE_EST_SETTLE_DONE_MS_DEFAULT    250U
#define ANGLE_EST_SETTLE_MAX_MS_DEFAULT     2000U
#define ANGLE_EST_BIAS_ENABLE_DEFAULT       0U      /* tam tat hoc bias */
#define ANGLE_EST_BIAS_IN_FLIGHT_DEFAULT    0U
#define ANGLE_EST_BIAS_KI_GAIN_DEFAULT      1.0f
#define ANGLE_EST_DEADBAND_DEFAULT          0.0f    /* rad */

#define FILTER_GYRO_CUTOFF_HZ_DEFAULT   30.0f
#define FILTER_ACCEL_CUTOFF_HZ_DEFAULT  5.0f
#define FILTER_CF_ALPHA_GROUND_DEFAULT  0.9975f
/* Khi bay, accel chi do luc day doc truc Z body (ax, ay ~ 0) nen goc accel
 * luon ~0 du drone dang nghieng that -> giam manh trong so accel khi bay */
#define FILTER_CF_ALPHA_FLIGHT_DEFAULT  0.99975f

/* Kep vao khoang an toan, tinh lai he so (giu trang thai bo loc). 1 = hop le */
uint8_t Controller_SetFilterTuning(ControlSystem_t *sys, const FilterTuning_t *tuning);
const FilterTuning_t *Controller_GetFilterTuning(void);
/* 1 = da nhan tham so bo loc tu PC tu luc khoi dong */
uint8_t Controller_FilterTuningReceived(void);

#endif /* APP_CONFIG_FILTER_PARAMS_H_ */
