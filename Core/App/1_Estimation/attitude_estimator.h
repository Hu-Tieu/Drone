#ifndef APP_1_ESTIMATION_ATTITUDE_ESTIMATOR_H_
#define APP_1_ESTIMATION_ATTITUDE_ESTIMATOR_H_

/* Uoc luong tu the: complementary filter (gyro predict + accel/mag correct). */
#include "flight_types.h"

#define GYRO_ANGLE 1
#define ACCEL_ANGLE 2
#define MAG_ANGLE 3

/* ============================================================
 *                  ATTITUDE ESTIMATOR
 * ============================================================ */

typedef struct {
    float alpha;
    float dt;
    float angle;
    float bias;          /* [rad/s] bias goc-rate hoc online (tru o buoc predict) */
    float accel_weight;  /* [0..1] trong so tin accel o lan correct gan nhat (debug) */
} ComplementaryFilter_t;

typedef struct {
    ComplementaryFilter_t phi;
    ComplementaryFilter_t theta;
    ComplementaryFilter_t psi;

    /* Pha "settle" sau khi tiep dat: keo goc ve accel nhanh, khoa hoc bias */
    uint8_t  was_in_flight;
    uint8_t  settle_active;
    uint16_t settle_ticks;     /* so lan correct accel tu luc tiep dat */
    uint16_t settle_ok_ticks;  /* so lan lien tiep sai so goc da nho */
} AttitudeEstimator_t;

void CF_Init(ComplementaryFilter_t *f, float alpha, float T);
/* TYPE = GYRO_ANGLE (predict 800 Hz), ACCEL_ANGLE (correct 200 Hz), MAG_ANGLE (yaw 25 Hz) */
void Estimator_Angle(DroneState_t *state, AttitudeEstimator_t *estimator,uint8_t TYPE);
void Convert_BodyToWorld(DroneState_t *state);

#endif /* APP_1_ESTIMATION_ATTITUDE_ESTIMATOR_H_ */
