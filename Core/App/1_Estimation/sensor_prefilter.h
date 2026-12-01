#ifndef APP_1_ESTIMATION_SENSOR_PREFILTER_H_
#define APP_1_ESTIMATION_SENSOR_PREFILTER_H_

#include "flight_types.h"
#include "Lib/lowpass_filter.h"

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

/* ============================================================
 *          Bu nhiet IMU (Prefilter_ApplyTempComp)
 * ============================================================ */
#define TEMP_COMP_ENABLE_DEFAULT        1U
#define TEMP_COMP_T0_C                  30.0f
#define TEMP_COMP_GX_RAD_S_PER_C        (-0.0139f * (float)M_PI / 180.0f)
#define TEMP_COMP_GY_RAD_S_PER_C        (-0.0057f * (float)M_PI / 180.0f)
#define TEMP_COMP_GZ_RAD_S_PER_C        (-0.0020f * (float)M_PI / 180.0f)
#define TEMP_COMP_AX_M_S2_PER_C         (+0.01762f)
#define TEMP_COMP_AY_M_S2_PER_C         (+0.00419f)
#define TEMP_COMP_AZ_M_S2_PER_C         (0.0f)
#define TEMP_COMP_T_MIN_C               (-20.0f)
#define TEMP_COMP_T_MAX_C               (85.0f)
#define TEMP_COMP_T_LPF_K               0.3f

/* ============================================================
 * Loc thong thap tung cam bien, ghi ket qua vao DroneState_t
 * ============================================================ */
void Prefilter_Gyro(DroneSensor_t *sensor,DroneState_t *state, GyroLPF_t *gyro_lpf);
void Prefilter_Accel(DroneSensor_t *sensor,DroneState_t *state, AccelLPF_t *accel_lpf);
void Prefilter_Mag(DroneSensor_t *sensor,DroneState_t *state, MagLPF_t *mag_lpf);
void Prefilter_Baro(DroneSensor_t *sensor,DroneState_t *state, FirstOrderLPF_t *baro_lpf);

/* ============================================================
 *                    FILTER BYPASS (DEBUG)
 * ============================================================ */
#define PREFILTER_BYPASS_GYRO       0x01U
#define PREFILTER_BYPASS_ACCEL      0x02U
#define PREFILTER_BYPASS_MAG        0x04U
#define PREFILTER_BYPASS_BARO       0x08U
#define PREFILTER_BYPASS_TEMPCOMP   0x10U
#define PREFILTER_BYPASS_ALL        0x1FU

void Prefilter_SetBypass(uint8_t mask);
uint8_t Prefilter_GetBypass(void);
void Prefilter_ApplyTempComp(ControlSystem_t *sys, uint8_t imu_mode);
float Prefilter_GetTempC(void);
uint8_t Prefilter_TempCompReady(void);

#endif
