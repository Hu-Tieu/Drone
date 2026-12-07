#ifndef DRIVERS_RF24_TELEM_BLOCKS_H_
#define DRIVERS_RF24_TELEM_BLOCKS_H_

#include <stdint.h>
#include "flight_system.h"
#include "telem_fields.h"
#include "TOF/tof.h"
#include "1_Estimation/ins_ekf/ins_ekf.h"
#include "1_Estimation/ins_ekf/ins_app.h"

/* ============================================================
 *                 FIELD TELEMETRY: LAYOUT
 * ============================================================ */
#define TB_CONTAINER_ID          20U
#define TB_PAYLOAD_BYTES         30U
#define TB_RECORD_MAX            (TB_PAYLOAD_BYTES - 1U)
#define TB_CONTAINERS            2U
#define TB_MAX_GROUPS            20U
#define TB_ENTRIES_PER_CMD       5U

#define TB_CFG_FLAG_CLEAR        0x01U
#define TB_CFG_FLAG_COMMIT       0x02U

#define TB_PROFILE_LEGACY        0U
#define TB_PROFILE_BLOCKS        1U

#define TB_GRP_IMU               32U
#define TB_GRP_MAG               33U
#define TB_GRP_BARO              34U
#define TB_GRP_GPS_POS           35U
#define TB_GRP_GPS_VEL           36U
#define TB_GRP_TOF               37U
#define TB_GRP_GPS_COV           38U
#define TB_GRP_STAT              39U
#define TB_GRP_EKF_INNOV         40U
#define TB_GRP_EKF_ST1           41U
#define TB_GRP_EKF_ST2           42U
#define TB_GRP_EKF_ST3           43U
#define TB_GRP_EKF_ST4           44U
#define TB_GRP_EKF_SIG1          45U
#define TB_GRP_EKF_SIG2          46U
#define TB_GRP_EKF_OUT           47U
#define TB_GRP_EKF_CFG           48U
#define TB_GRP_EKF_CKPT          49U

#define TB_IMU_ACC_SCALE         400.0f
#define TB_IMU_GYRO_SCALE        2000.0f
#define TB_MAG_SCALE             100.0f
#define TB_TEMP_SCALE            100.0f
#define TB_GPS_RHO_SCALE         100.0f
#define TB_GPS_SIG_INVALID       65535U

#define TB_IMU_QUEUE             16U
#define TB_INNOV_QUEUE           32U

/* ============================================================
 *                 SENSOR GROUP SAMPLES
 * ============================================================ */
typedef struct __attribute__((packed))
{
    uint16_t t01;
    int16_t  acc[3];
    int16_t  gyro[3];
    int16_t  temp;
} TbImu_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    int16_t  mag[3];
    int16_t  mag_chip[3];
    uint16_t cal_crc;
} TbMag_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    float    pressure_pa;
    int16_t  temp;
} TbBaro_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    uint32_t itow_ms;
    int32_t  lat_e7;
    int32_t  lon_e7;
    int32_t  hmsl_mm;
    uint8_t  update_count;
} TbGpsPos_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    uint8_t  update_count;
    int16_t  vel_mm_s[3];
    uint16_t h_acc_mm;
    uint16_t v_acc_mm;
    uint16_t s_acc_mm_s;
    uint16_t pdop_x100;
    uint8_t  num_sv;
    uint8_t  fix;
} TbGpsVel_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    uint32_t itow_ms;
    uint16_t pos_sig_mm[3];
    uint16_t vel_sig_mm_s[3];
    int8_t   pos_rho[3];
    int8_t   vel_rho[3];
    uint8_t  valid;
} TbGpsCov_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    int16_t  distance_mm;
    uint16_t sample_seq;
    uint16_t sigma_x10;
    uint16_t signal_x10;
    uint16_t ambient_x100;
    uint8_t  status;
    uint8_t  n_targets;
} TbTof_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    uint8_t  profile;
    uint8_t  n_groups;
    uint8_t  cfg_count;
    uint8_t  imu_queue_max;
    uint16_t imu_dropped;
    uint16_t sample_overwritten;
    uint16_t record_deferred;
    uint16_t frames_built;
    uint16_t cfg_crc;
    uint8_t  filter_bypass;
    uint16_t imu_gap;
    uint16_t tv_def_crc;
    uint16_t tv_cfg_crc;
    uint16_t tv_deferred;
    uint8_t  tv_n_vars;
} TbStat_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    uint8_t  code;
    float    y;
    float    sqrt_s;
    uint16_t ratio_x100;
    uint8_t  reject_run;
} TbEkfInnov_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    float    p[3];
    float    v[3];
    uint8_t  flags;
} TbEkfSt1_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    float    q[4];
    float    b_baro;
    uint16_t n_reset;
} TbEkfSt2_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    float    bg[3];
    float    ba[3];
} TbEkfSt3_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    float    bgps[3];
    float    p_d_gnd;
    uint16_t cpu_us;
    uint16_t cpu_max_us;
} TbEkfSt4_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    uint16_t sig[9];
} TbEkfSig1_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    uint16_t sig[10];
} TbEkfSig2_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    float    p[3];
    int16_t  v[3];
    int16_t  euler[3];
} TbEkfOut_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    uint8_t  state;
    uint8_t  flags;
    uint16_t use_mask;
    uint8_t  run_id;
    uint16_t t_align0;
    uint16_t t_align1;
    uint16_t align_n;
    uint16_t cfg_crc;
    uint16_t imu_ovf;
    uint16_t q_ovf;
    uint16_t innov_lost;
    uint8_t  n_nan;
} TbEkfCfg_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    uint8_t  ck_id;
    uint8_t  ck_idx;
    uint8_t  data[INS_APP_CKPT_CHUNK];
} TbEkfCkpt_t;

typedef struct __attribute__((packed))
{
    uint8_t id;
    uint8_t seq_lo;
    uint8_t data[TB_PAYLOAD_BYTES];
} TbContainer_t;

_Static_assert(sizeof(TbImu_t) == 16, "TbImu size");
_Static_assert(sizeof(TbMag_t) == 16, "TbMag size");
_Static_assert(sizeof(TbBaro_t) == 8, "TbBaro size");
_Static_assert(sizeof(TbGpsPos_t) == 19, "TbGpsPos size");
_Static_assert(sizeof(TbGpsVel_t) == 19, "TbGpsVel size");
_Static_assert(sizeof(TbGpsCov_t) == 25, "TbGpsCov size");
_Static_assert(sizeof(TbTof_t) == 14, "TbTof size");
_Static_assert(sizeof(TbStat_t) == 26, "TbStat size");
_Static_assert(sizeof(TbContainer_t) == 32, "TbContainer size");
_Static_assert(sizeof(TbEkfInnov_t) == 14, "TbEkfInnov size");
_Static_assert(sizeof(TbEkfSt1_t) == 27, "TbEkfSt1 size");
_Static_assert(sizeof(TbEkfSt2_t) == 24, "TbEkfSt2 size");
_Static_assert(sizeof(TbEkfSt3_t) == 26, "TbEkfSt3 size");
_Static_assert(sizeof(TbEkfSt4_t) == 22, "TbEkfSt4 size");
_Static_assert(sizeof(TbEkfSig1_t) == 20, "TbEkfSig1 size");
_Static_assert(sizeof(TbEkfSig2_t) == 22, "TbEkfSig2 size");
_Static_assert(sizeof(TbEkfOut_t) == 26, "TbEkfOut size");
_Static_assert(sizeof(TbEkfCfg_t) == 22, "TbEkfCfg size");
_Static_assert(sizeof(TbEkfCkpt_t) == 28, "TbEkfCkpt size");

/* ============================================================
 *                           API
 * ============================================================ */
uint8_t TelemBlocks_ConfigChunk(uint8_t profile, uint8_t flags, uint8_t n, const int16_t *vals);
uint8_t TelemBlocks_Profile(void);

uint32_t TelemBlocks_Tick01(void);
uint32_t TelemBlocks_Tick01FromCyc(uint32_t t_cyc);

void TelemBlocks_OnAccel(const IMU_Data_t *imu, uint32_t t01, const float gyro_mean[3]);
void TelemBlocks_OnMag(const IMU_Data_t *imu, uint32_t t01);
void TelemBlocks_OnBaro(const Baro_Data_t *baro, uint32_t t01);
void TelemBlocks_OnGps(const GPS_Data_t *gps, uint32_t t01);
void TelemBlocks_OnGpsCov(const GPS_Data_t *gps, uint32_t t01);
void TelemBlocks_OnTof(int16_t distance_mm, uint16_t sample_seq, uint32_t t01, const TofQuality_t *q);
void TelemBlocks_OnInsUpd(uint32_t t01, const InsUpd_t *upd, uint8_t n, const uint16_t *reject_run);

void TelemBlocks_Pack(TbContainer_t out[TB_CONTAINERS], uint16_t seq, const ControlSystem_t *sys);

#endif
