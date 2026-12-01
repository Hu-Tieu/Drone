#ifndef APP_1_ESTIMATION_ALTITUDE_ESTIMATOR_H_
#define APP_1_ESTIMATION_ALTITUDE_ESTIMATOR_H_

#include "flight_types.h"

/* ============================================================
 *                 ALTITUDE ESTIMATOR / HOLD
 * ============================================================ */

/* ============================================================
 *     Uoc luong (complementary bac 3: h, v, bias accel)
 * ============================================================ */
#define ALT_EST_TAU_TOF_S        2.0f
#define ALT_EST_TAU_BARO_S       2.5f
#define ALT_EST_ACCEL_LIMIT      15.0f
#define ALT_EST_BIAS_MAX         1.0f

#define ALT_TOF_MIN_MM           20L
#define ALT_TOF_MAX_MM           3000L
#define ALT_TOF_MIN_COS          0.906f
#define ALT_TOF_TIMEOUT_MS       500U
#define ALT_TOF_GATE_M           0.15f
#define ALT_TOF_GATE_GROW_M_S    0.5f
#define ALT_TOF_SLOPE_TOL_M_S    0.3f
#define ALT_TOF_JUMP_CONFIRM     3U
#define ALT_TOF_REANCHOR_MS      600U
#define ALT_TOF_STEP_MAX_M       0.15f
#define ALT_EST_H_MIN_M          (-0.5f)
#define ALT_EST_V_MAX_M_S        4.0f

#define ALT_BARO_READY_TICKS     200U
#define ALT_BARO_OFFSET_ALPHA    0.01f
#define ALT_BARO_TIMEOUT_MS      200U

typedef enum {
    ALT_SRC_NONE = 0U,
    ALT_SRC_TOF  = 1U,
    ALT_SRC_BARO = 2U,
} AltSource_t;

typedef struct {
    float h;
    float v;
    float accel_bias;
    uint8_t initialized;
    uint8_t valid;
    uint8_t source;

    uint16_t tof_last_seq;
    uint32_t tof_last_ms;
    uint8_t  tof_reject_count;
    uint8_t  tof_rejected;
    float    tof_rej_h;
    uint32_t tof_rej_ms;
    uint32_t tof_rej_start_ms;
    uint32_t tof_height_ms;
    uint8_t  reanchor_count;
    float    tof_height;
    float    corr_err;
    float    corr_left_s;

    float    baro_height;
    float    baro_offset;
    uint8_t  baro_offset_valid;
    uint16_t baro_ready_ticks;
    uint16_t baro_last_seq;
    uint32_t baro_last_ms;
    uint16_t baro_stale_count;

    float reset_delta;
} AltitudeEstimator_t;

/* ============================================================
 * Altitude (goi o VELOCITY_LOOP_HZ, sau Attitude_BodyToWorld)
 * ============================================================ */
void AltEst_Reset(AltitudeEstimator_t *e);
void AltEst_Update(ControlSystem_t *sys);

#endif
