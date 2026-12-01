#ifndef APP_1_ESTIMATION_ATTITUDE_EKF_H_
#define APP_1_ESTIMATION_ATTITUDE_EKF_H_

#include "flight_types.h"

/* ============================================================
 *              ATTITUDE EKF (ERROR-STATE, QUATERNION)
 * ============================================================ */
#define ATT_EKF_NG_GROUND_DPS        0.006f
#define ATT_EKF_NG_FLIGHT_DPS        0.05f
#define ATT_EKF_SBG_DPS_RTS          0.0007f
#define ATT_EKF_ACC_GROUND_DEG       0.006f
#define ATT_EKF_ACC_FLIGHT_DEG       0.03f
#define ATT_EKF_MAG_SIGMA_DEG        5.0f
#define ATT_EKF_P0_ANGLE_DEG         5.0f
#define ATT_EKF_P0_YAW_DEG           30.0f
#define ATT_EKF_P0_BIAS_DPS          0.02f
#define ATT_EKF_W_MIN                0.05f
#define ATT_EKF_ACC_GATE             50.0f
#define ATT_EKF_MAG_GATE             25.0f
#define ATT_EKF_GATE_RUN_MAX         200U
#define ATT_EKF_GATE_RUN_MAG_MAX     50U
#define ATT_EKF_ACC_LAG_S            0.032f
#define ATT_EKF_GYRO_SF_RTS          0.005f
#define ATT_EKF_STAT_NORM_M_S2       0.3f
#define ATT_EKF_STAT_RATE_DPS        8.0f
#define ATT_EKF_STAT_LEARN_TICKS     200U
#define ATT_EKF_REINIT_ANGLE_DEG     2.0f
#define ATT_EKF_REINIT_YAW_DEG       10.0f
#define ATT_EKF_REINIT_BIAS_DPS      1.0f
#define ATT_EKF_P_FLOOR              1.0e-12f
#define ATT_EKF_BIAS_MAX_RAD_S       (5.0f * (float)M_PI / 180.0f)

#define ATT_EKF_FLAG_INIT            0x01U
#define ATT_EKF_FLAG_ACC_USED        0x02U
#define ATT_EKF_FLAG_ACC_GATED       0x04U
#define ATT_EKF_FLAG_MAG_USED        0x08U
#define ATT_EKF_FLAG_MAG_GATED       0x10U
#define ATT_EKF_FLAG_IN_FLIGHT       0x20U
#define ATT_EKF_FLAG_STATIONARY      0x40U

typedef struct {
    float q[4];
    float bg[3];
    float P[36];
    float euler[3];
    float nis_acc;
    float nis_mag;
    float acc_weight;
    uint8_t initialized;
    uint8_t flags;
    uint8_t in_flight;
    uint32_t acc_updates;
    uint32_t acc_gated;
    uint32_t mag_updates;
    uint32_t mag_gated;
    uint16_t acc_gate_run;
    uint16_t mag_gate_run;
    uint8_t stationary;
    uint16_t stationary_ticks;
    uint8_t reinit_count;
} AttEkf_t;

void AttEkf_Reset(AttEkf_t *e);
void AttEkf_ResetBias(AttEkf_t *e);
void AttEkf_Predict(AttEkf_t *e, const DroneState_t *state);
void AttEkf_UpdateAccel(AttEkf_t *e, const DroneState_t *state);
void AttEkf_UpdateMag(AttEkf_t *e, const DroneState_t *state);

#endif
