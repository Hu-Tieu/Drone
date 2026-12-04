#ifndef APP_1_ESTIMATION_ALTITUDE_SOURCE_H_
#define APP_1_ESTIMATION_ALTITUDE_SOURCE_H_

#include <stdint.h>
#include "1_Estimation/altitude_estimator.h"
#include "1_Estimation/attitude_source.h"

/* ============================================================
 *        ALTITUDE SOURCE (ALT_EST / INS EKF19 FALLBACK)
 * ============================================================ */
#define ALT_SRC_EST             0U
#define ALT_SRC_INS             1U
#define ALT_SRC_BLEND_TAU_S     1.0f
#define ALT_SRC_AID_MAX_TICKS   5000U

typedef struct {
    float h;
    float v;
    uint8_t valid;
    uint8_t src;
    uint8_t has_out;
    uint8_t ins_run_id;
    uint8_t has_gnd_ref;
    float gnd_ref;
    float v_off;
    float reset_delta;
    uint32_t n_switch;
} AltSrc_t;

void AltSrc_Reset(AltSrc_t *s);
uint8_t AltSrc_InsUsable(const AttSrc_t *a);
void AltSrc_Update(AltSrc_t *s, AltitudeEstimator_t *e, const AttSrc_t *a, float dt);

#endif
