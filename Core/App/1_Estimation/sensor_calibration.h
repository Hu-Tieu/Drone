#ifndef APP_1_ESTIMATION_SENSOR_CALIBRATION_H_
#define APP_1_ESTIMATION_SENSOR_CALIBRATION_H_

/* Hieu chuan luc chay: bias gyro, muc nghieng accel, trim goc. */
#include "flight_types.h"

typedef struct {
    uint8_t angle_active;
    uint8_t rate_active;
    uint16_t angle_count;
    uint16_t rate_count;
    float angle_sum_x;
    float angle_sum_y;
    float angle_accel_sum_x;
    float angle_accel_sum_y;
    float angle_accel_sum_x_raw;
    float angle_accel_sum_y_raw;
    float angle_accel_sum_z_raw;
    float rate_sum_p;
    float rate_sum_q;
    float rate_sum_r;
} ResetCalibration_t;

#define CALIB_TCOMP_WAIT_SAMPLES        1600U         /* calib cho nhiet chip toi da 2 s (800 Hz) */

void Controller_RequestAngleReset(ControlSystem_t *sys);
void Controller_RequestRateReset(ControlSystem_t *sys);
void Controller_ProcessResetCalibration(ControlSystem_t *sys);
/* Offset accel + trim level tu PC. capture_trim = 1: lay goc trung binh cua
 * lan reset goc tiep theo lam trim (ke mat phang motor nam ngang truoc). */
void Controller_ApplyAccelCalibration(ControlSystem_t *sys, const float offset_m_s2[3],
                                      float trim_roll_rad, float trim_pitch_rad,
                                      uint8_t capture_trim);

#endif /* APP_1_ESTIMATION_SENSOR_CALIBRATION_H_ */
