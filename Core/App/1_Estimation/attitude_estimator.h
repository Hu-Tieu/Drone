#ifndef APP_1_ESTIMATION_ATTITUDE_ESTIMATOR_H_
#define APP_1_ESTIMATION_ATTITUDE_ESTIMATOR_H_

#include "flight_types.h"

#define GYRO_ANGLE 1
#define ACCEL_ANGLE 2
#define MAG_ANGLE 3

/* ============================================================
 *                     ATTITUDE ESTIMATOR
 * ============================================================ */

typedef struct {
    float alpha;
    float dt;
    float angle;
    float bias;
    float accel_weight;
} ComplementaryFilter_t;

typedef struct {
    ComplementaryFilter_t phi;
    ComplementaryFilter_t theta;
    ComplementaryFilter_t psi;

    uint8_t  was_in_flight;
    uint8_t  settle_active;
    uint16_t settle_ticks;
    uint16_t settle_ok_ticks;
} AttitudeEstimator_t;

void CF_Init(ComplementaryFilter_t *f, float alpha, float T);
void Attitude_Update(DroneState_t *state, AttitudeEstimator_t *estimator,uint8_t TYPE);
void Attitude_BodyToWorld(DroneState_t *state);

#endif
