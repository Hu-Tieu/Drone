#ifndef APP_1_ESTIMATION_INS_APP_H_
#define APP_1_ESTIMATION_INS_APP_H_

#include <stdint.h>
#include "ins_horizon.h"
#include "IMU/imu.h"
#include "GPS/gps.h"

/* ============================================================
 *                INS EKF19 SHADOW (FIRMWARE GLUE)
 * ============================================================ */
#define INS_APP_ALIGN_N          2000U
#define INS_APP_START_MARGIN     200U
#define INS_APP_DEFAULT_ENABLE   1U
#define INS_APP_DEFAULT_QUANT    1U
#define INS_APP_DEFAULT_CTRL     1U
#define INS_APP_DEFAULT_ALT      0U

#define INS_APP_GYRO_SCALE       2000.0
#define INS_APP_ACC_SCALE        400.0
#define INS_APP_MAG_SCALE        100.0

#define INS_ST_OFF               0U
#define INS_ST_ALIGN             1U
#define INS_ST_RUN               2U

#define INS_FLAG_QUANT           0x01U
#define INS_FLAG_ENABLE          0x02U
#define INS_FLAG_HAS_MAG         0x04U
#define INS_FLAG_MOTORS_OFF      0x08U
#define INS_FLAG_NAN             0x10U
#define INS_FLAG_CF_ONLY         0x20U
#define INS_FLAG_CTRL            0x40U
#define INS_FLAG_NOAID           0x80U

#define INS_USE_BGPS             0x0100U
#define INS_USE_BBARO            0x0200U
#define INS_USE_GRAV             0x0400U
#define INS_USE_ALL_MEAS         0x00FEU

#define INS_EG_FLAG_QUANT        0x0001U
#define INS_EG_FLAG_ENABLE       0x0002U
#define INS_EG_FLAG_CF_ONLY      0x0004U
#define INS_EG_FLAG_ALT          0x0008U

#define INS_APP_CKPT_PERIOD      50000U
#define INS_APP_CKPT_CHUNK       24U
#define INS_APP_CKPT_HDR         29U
#define INS_APP_CKPT_BUF         (INS_CKPT_MAX + INS_APP_CKPT_HDR + 2U)

#define INS_IN_IMU               0U
#define INS_IN_MAG               1U
#define INS_IN_BARO              2U
#define INS_IN_GPS               3U
#define INS_IN_TOF               4U
#define INS_IN_N                 5U

typedef struct {
    uint8_t state;
    uint8_t flags;
    uint8_t run_id;
    uint16_t use_mask;
    uint32_t t_align0;
    uint32_t t_align1;
    uint32_t t_last_imu;
    uint32_t align_n;
    uint32_t n_nan;
    uint32_t cpu_last_cyc;
    uint32_t cpu_max_cyc;
    uint32_t last_gps_count;
    uint32_t align_cyc;
    uint32_t n_service;
    uint32_t t_in[INS_IN_N];
    uint32_t n_ckpt;
} InsAppStatus_t;

void InsApp_Init(void);
uint8_t InsApp_Command(uint16_t use_mask, uint16_t flags);
void InsApp_Restart(void);

void InsApp_OnGyro(const IMU_Data_t *imu);
void InsApp_OnAccel(const IMU_Data_t *imu, uint32_t t01, uint8_t motors_off, float gyro_mean[3]);
void InsApp_OnMag(const IMU_Data_t *imu, uint32_t t01);
void InsApp_OnBaro(float pressure_pa, uint32_t t01);
void InsApp_OnGps(const GPS_Data_t *gps, uint32_t t01);
void InsApp_OnTof(int16_t distance_mm, uint16_t sigma_x10, uint8_t valid, uint32_t t01);
uint8_t InsApp_Service(void);
uint8_t InsApp_Busy(void);
void InsApp_SetCtrlActive(uint8_t on);
uint8_t InsApp_AltWanted(void);

const InsAppStatus_t *InsApp_Status(void);
const InsHz_t *InsApp_Horizon(void);
const InsCfg_t *InsApp_Cfg(void);
uint16_t InsApp_CfgCrc(void);

uint8_t InsApp_CkptChunk(uint8_t *id, uint8_t *idx, uint16_t *t01, uint8_t data[INS_APP_CKPT_CHUNK]);
void InsApp_CkptAck(void);

#endif
