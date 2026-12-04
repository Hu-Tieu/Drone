#ifndef APP_1_ESTIMATION_ATTITUDE_SOURCE_H_
#define APP_1_ESTIMATION_ATTITUDE_SOURCE_H_

#include <stdint.h>
#include "flight_types.h"
#include "1_Estimation/attitude_estimator.h"

/* ============================================================
 *          ATTITUDE SOURCE (INS EKF19 / CF FALLBACK)
 * ============================================================ */
#define ATT_SRC_CF          0U
#define ATT_SRC_INS         1U
#define ATT_SRC_BLEND_TAU_S 1.0f

typedef struct {
    uint8_t src;
    uint8_t has_out;
    uint8_t has_ins;
    uint8_t run_id;
    float ins[3];
    float ins_pd;
    float ins_vd;
    float ins_pn;
    float ins_pe;
    float ins_vn;
    float ins_ve;
    float gnd_pd;
    uint8_t has_gnd;
    float off[3];
    float out[3];
    uint32_t n_switch;
    uint32_t cyc_last;
    uint32_t cyc_max;
} AttSrc_t;

void AttSrc_Reset(AttSrc_t *s);
void AttSrc_OnInsSample(AttSrc_t *s, const DroneState_t *state);
void AttSrc_Apply(AttSrc_t *s, DroneState_t *state, const AttitudeEstimator_t *cf, float dt);

#endif
