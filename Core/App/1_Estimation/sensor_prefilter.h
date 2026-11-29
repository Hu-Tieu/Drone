#ifndef APP_1_ESTIMATION_SENSOR_PREFILTER_H_
#define APP_1_ESTIMATION_SENSOR_PREFILTER_H_

/* Tien xu ly cam bien: bu nhiet IMU + loc thong thap gyro/accel/mag/baro. */
#include "flight_types.h"
#include "Lib/lowpass_filter.h"
#include "1_Estimation/attitude_estimator.h"   /* tham so estimator (khong dung) cua *_LPF */

typedef struct {
    FirstOrderLPF_t ax;
    FirstOrderLPF_t ay;
    FirstOrderLPF_t az;
} AccelLPF_t;

typedef struct {
    SecondOrderLPF_t p;
    SecondOrderLPF_t q;
    SecondOrderLPF_t r;
} GyroLPF_t;

typedef struct {
    FirstOrderLPF_t mx;
    FirstOrderLPF_t my;
    FirstOrderLPF_t mz;
} MagLPF_t;

/* ---- Bu nhiet IMU (Controller_ApplyTempComp) ----
 * Do 29/11/2026 (say nong 31 -> 48 C roi de nguoi, khong tre, tuyen tinh):
 * x_bu = x - k * (T - TEMP_COMP_T0_C), T = nhiet do chip BMX160 (loc).
 * He so theo truc than FRD dung nhu sensor.imu (sau anh xa truc, truoc LPF).
 * Bu ve T0 co dinh -> rate_offset, offset accel, trim, bias hoc duoc deu nam
 * trong mien "da quy ve T0" nen tu dung o moi nhiet do. Doi T0 / bat tat bu
 * -> nen reset sensor + calib offset/trim lai.
 * Bao cao: d:/TAI_LIEU/doan1/02_Report/IMU/03_temperature */
#define TEMP_COMP_ENABLE_DEFAULT        1U
#define TEMP_COMP_T0_C                  30.0f
#define TEMP_COMP_GX_RAD_S_PER_C        (-0.0139f * (float)M_PI / 180.0f)
#define TEMP_COMP_GY_RAD_S_PER_C        (-0.0057f * (float)M_PI / 180.0f)
#define TEMP_COMP_GZ_RAD_S_PER_C        (-0.0020f * (float)M_PI / 180.0f)
#define TEMP_COMP_AX_M_S2_PER_C         (+0.01762f)   /* +1.80 mg/C */
#define TEMP_COMP_AY_M_S2_PER_C         (+0.00419f)   /* +0.43 mg/C */
#define TEMP_COMP_AZ_M_S2_PER_C         (0.0f)        /* ~0 (do: -0.04 mg/C) */
#define TEMP_COMP_T_MIN_C               (-20.0f)      /* ngoai khoang -> bo mau nhiet */
#define TEMP_COMP_T_MAX_C               (85.0f)
#define TEMP_COMP_T_LPF_K               0.3f          /* moi lan co nhiet moi (~1.4 Hz) */

/* --- Loc thong thap tung cam bien, ghi ket qua vao DroneState_t --- */
void Gyro_LPF(DroneSensor_t *sensor,DroneState_t *state, AttitudeEstimator_t *estimator,GyroLPF_t *gyro_lpf);
void Accel_LPF(DroneSensor_t *sensor,DroneState_t *state, AttitudeEstimator_t *estimator, AccelLPF_t *accel_lpf);
void Mag_LPF(DroneSensor_t *sensor,DroneState_t *state, AttitudeEstimator_t *estimator, MagLPF_t *mag_lpf);
void Barometer_LPF(DroneSensor_t *sensor,DroneState_t *state, AttitudeEstimator_t *estimator, FirstOrderLPF_t *baro_lpf);

/* Bu nhiet mau IMU vua pop (sys->sensor.imu), goi TRUOC moi buoc xu ly.
 * imu_mode >= 1: mau co accel moi (chi bu accel khi do, tranh tru chong). */
void Controller_ApplyTempComp(ControlSystem_t *sys, uint8_t imu_mode);
/* Nhiet do chip da loc [degC] dung cho bu; NAN neu chua co */
float Controller_GetTempCompT(void);
/* 1 = da co nhiet do chip hop le (bu nhiet co hieu luc) */
uint8_t Controller_TempCompReady(void);

#endif /* APP_1_ESTIMATION_SENSOR_PREFILTER_H_ */
