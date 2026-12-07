#ifndef APP_1_ESTIMATION_INS_HORIZON_H_
#define APP_1_ESTIMATION_INS_HORIZON_H_

#include "ins_ekf.h"

/* ============================================================
 *   TRUC THOI GIAN TRE + TIEN XU LY (PYTHON TWIN: horizon.py)
 * ============================================================ */
#define INS_TICK_S            1.0e-4f
#define INS_LAG_MARGIN_TICKS  100U
#define INS_DT_MAX_TICKS      20000U
#define INS_DT_SUB_TICKS      100U
#define INS_GAP_TICKS         125U
#define INS_BARO_AVG_N        5U
#define INS_IMU_BUF           64U
#define INS_MEAS_Q            32U
#define INS_MEAS_NZ           4U

#define INS_STAT_N            100U
#define INS_STAT_GYRO_STD     (0.5f * INS_PI / 180.0f)
#define INS_STAT_ACC_DEV      0.1f
#define INS_ZARU_BLOCKS       2U
#define INS_GRAV_N            20U

#define INS_CKPT_VER          3U
#define INS_CKPT_MAX          1800U

#define INS_MO_OFF            0x01U
#define INS_MO_GND            0x02U

typedef struct {
    uint32_t t;
    float w[3];
    float f[3];
    uint8_t mo;
} InsImu_t;

typedef struct {
    uint8_t kind;
    uint32_t t;
    float z[INS_MEAS_NZ];
} InsMeasItem_t;

typedef struct {
    uint32_t n;
    double sw[3];
    double sww[3];
    double sf[3];
    double zaru_sum[3];
    uint32_t zaru_n;
    uint32_t zaru_blocks;
    uint8_t stationary;
} InsStat_t;

typedef void (*InsUpdCb_t)(void *ctx, uint32_t t, const InsUpd_t *u, uint8_t n);
typedef void (*InsStepCb_t)(void *ctx, uint32_t t, const InsEkf_t *e);

typedef struct {
    InsEkf_t ekf;
    InsImu_t imu[INS_IMU_BUF];
    uint32_t imu_head;
    uint32_t imu_n;
    InsMeasItem_t q[INS_MEAS_Q];
    uint32_t nq;
    uint32_t lag;
    uint32_t gps_delay;
    uint32_t t_ekf;
    uint8_t has_t;

    uint32_t baro_t[INS_BARO_AVG_N];
    float baro_p[INS_BARO_AVG_N];
    uint32_t baro_n;
    float p0_baro;
    uint8_t has_p0;

    int32_t lat0;
    int32_t lon0;
    int32_t h0;
    float k_n;
    float k_e;
    uint8_t has_origin;

    InsStat_t stat;
    uint8_t use_stat;
    float stat_g;

    uint32_t grav_n;
    uint32_t grav_t0;
    uint32_t grav_dsum;
    double grav_sf[3];
    uint32_t t_aid;
    uint8_t has_aid;
    uint32_t noaid_ticks;

    uint8_t deferred;
    uint8_t busy;
    uint8_t fkind;
    uint32_t fi;
    uint32_t nq_due;
    uint32_t t_cur;

    InsUpdCb_t on_upd;
    InsStepCb_t on_step;
    void *cb_ctx;

    uint32_t imu_overflow;
    uint32_t q_overflow;
} InsHz_t;

typedef struct {
    double sw[3];
    double sf[3];
    double sm[3];
    uint32_t n;
    uint32_t n_mag;
} InsAlign_t;

#define INS_ALIGN_GYRO_MAX   0.05f
#define INS_ALIGN_ACC_DEV    0.5f

void InsAlign_Reset(InsAlign_t *a);
uint8_t InsAlign_Still(const InsAlign_t *a, const float w[3], const float f[3]);
void InsAlign_PushImu(InsAlign_t *a, const float w[3], const float f[3]);
void InsAlign_PushMag(InsAlign_t *a, const float m[3]);
float InsAlign_FNorm(const InsAlign_t *a);
uint8_t InsAlign_Finish(const InsAlign_t *a, const InsCfg_t *cfg, uint8_t use_mag, InsNom_t *x0, float p0_diag[INS_N]);

void InsHz_Init(InsHz_t *h, const InsCfg_t *cfg, const InsNom_t *x0, const float p0_diag[INS_N]);
void InsHz_PushImu(InsHz_t *h, uint32_t t, const float w[3], const float f[3], uint8_t mo);
uint8_t InsHz_Service(InsHz_t *h);
void InsHz_SetStatG(InsHz_t *h, float g);
void InsHz_PushMeas(InsHz_t *h, uint8_t kind, uint32_t t_meas, const float *z, uint8_t nz);
void InsHz_SetOrigin(InsHz_t *h, int32_t lat_e7, int32_t lon_e7, int32_t hmsl_mm);
void InsHz_PushGps(InsHz_t *h, uint32_t t_rx, int32_t lat_e7, int32_t lon_e7, int32_t hmsl_mm, const float vel[3],
                   float s_acc, float h_acc);
void InsHz_PushBaro(InsHz_t *h, uint32_t t, float pressure_pa);
void InsHz_PushMag(InsHz_t *h, uint32_t t, const float m[3], float motor);
void InsHz_PushTof(InsHz_t *h, uint32_t t, float dist_m, float sig_m);
void InsHz_Output(const InsHz_t *h, InsNom_t *out, uint32_t *t_out);
float InsHz_BaroAlt(float p, float p0);

uint32_t InsHz_CkptSave(const InsHz_t *h, uint8_t *buf, uint32_t cap);
uint8_t InsHz_CkptLoad(InsHz_t *h, const InsCfg_t *cfg, const uint8_t *buf, uint32_t n,
                       const InsImu_t *imu, uint32_t n_imu);

#endif
