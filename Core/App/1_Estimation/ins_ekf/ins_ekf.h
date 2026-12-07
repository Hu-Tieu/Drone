#ifndef APP_1_ESTIMATION_INS_EKF_H_
#define APP_1_ESTIMATION_INS_EKF_H_

#include <stdint.h>

/* ============================================================
 *        INS EKF19 (ERROR-STATE, PYTHON TWIN: EKF19/ekf.py)
 * ============================================================ */
#define INS_N            19
#define INS_N_NOISE      16

#define INS_IP           0
#define INS_IV           3
#define INS_IA           6
#define INS_IBG          9
#define INS_IBA          12
#define INS_IBGPS        15
#define INS_IBBARO       18

#define INS_GV           1U
#define INS_GP           2U
#define INS_BARO         3U
#define INS_TOF          4U
#define INS_MAG          5U
#define INS_ZUPT         6U
#define INS_ZARU         7U
#define INS_GRAV         8U
#define INS_N_KIND       9U

#define INS_RESET_RUN_GV    10U
#define INS_RESET_RUN_GP    10U
#define INS_RESET_RUN_BARO  20U
#define INS_RESET_RUN_TOF   20U
#define INS_RESET_RUN_MAG   50U
#define INS_RESET_RUN_ZUPT  4U
#define INS_RESET_RUN_GRAV  50U

/* ==== MAG FIELD CHECK ==== */
#define INS_MAG_NORM_MIN  33.0f
#define INS_MAG_NORM_MAX  52.0f
#define INS_MAG_INC_REF   (3.0f * INS_PI / 180.0f)
#define INS_MAG_INC_DEV   (13.0f * INS_PI / 180.0f)
#define INS_MAG_MOT_X     2.60f
#define INS_MAG_MOT_Y     (-3.09f)
#define INS_MAG_MOT_Z     9.68f
#define INS_MAG_MOT_N     2.38f
#define INS_MAG_MOT_V     5.0f

#define INS_GAP_ACC_SIG  2.0f
#define INS_GAP_GYR_SIG  0.5f

typedef struct {
    float g;
    float r_b[3];
    float r_t[3];
    float mag_decl;
    float gps_delay_s;

    uint8_t use_bgps;
    uint8_t use_bbaro;
    uint8_t use_gv;
    uint8_t use_gp;
    uint8_t use_baro;
    uint8_t use_tof;
    uint8_t use_mag;
    uint8_t use_zupt;
    uint8_t use_zaru;
    uint8_t use_grav;

    float arw_g[3];
    float vrw_a[3];
    float vrw_a_fly[3];
    float rw_bg[3];
    float rw_ba[3];
    float gm_sig_gps[3];
    float gm_tau_gps[3];
    float rw_bbaro;

    float sig_gv[3];
    float gv_sacc_k;
    float gv_sacc0;
    float sig_gp_bgps[3];
    float gp_hacc_k;
    float sig_baro_ground;
    float baro_var_pa2[3];
    float baro_m_per_pa;
    float sig_tof;
    float tof_sig_min;
    float tof_sig_rel;
    float tof_sig_k;
    float tof_max_tilt_cos;
    float tof_min_m;
    float tof_max_m;
    float sig_mag_yaw;
    float sig_zupt;
    float sig_zupt_gnd;
    float tof_gnd_max;
    float zaru_window;
    float sig_grav;
    float k_grav;
    float noaid_s;

    float gate[INS_N_KIND];

    float p0_p;
    float p0_v;
    float p0_rp;
    float p0_yaw_mag;
    float p0_yaw_nomag;
    float p0_bg;
    float p0_ba;
    float p0_ba_xy;
    float p0_bbaro;
    float p_floor;
} InsCfg_t;

typedef struct {
    float p[3];
    float v[3];
    float q[4];
    float bg[3];
    float ba[3];
    float bgps[3];
    float bbaro;
} InsNom_t;

typedef struct {
    uint8_t kind;
    uint8_t axis;
    uint8_t accepted;
    uint8_t reset;
    float y;
    float sqrtS;
    float test_ratio;
} InsUpd_t;

typedef struct {
    const InsCfg_t *cfg;
    InsNom_t x;
    float P[INS_N][INS_N];
    uint8_t active[INS_N];
    float qc[INS_N_NOISE];
    uint16_t reject_run[INS_N_KIND];
    float omega_m[3];
    float p_d_gnd;
    uint8_t has_gnd;
    uint8_t has_duty;
    float duty;
    uint32_t n_reset;
    uint8_t noaid;
    float g_ref;
    uint8_t fly;
    uint8_t gnd;
} InsEkf_t;

void InsCfg_Default(InsCfg_t *c);
float InsEkf_MagMotor(float duty, float vbat);
uint8_t InsEkf_MagFieldOk(const InsEkf_t *e, const float z[4]);
void InsCfg_P0Diag(const InsCfg_t *c, uint8_t has_mag, float out[INS_N]);
float InsCfg_RBaro(const InsCfg_t *c, uint8_t has_duty, float duty);

void InsEkf_Init(InsEkf_t *e, const InsCfg_t *cfg, const InsNom_t *x0, const float p0_diag[INS_N]);
void InsEkf_PropagateNominal(const InsCfg_t *cfg, InsNom_t *x, const float w_m[3], const float f_m[3], float dt);
void InsEkf_Predict(InsEkf_t *e, const float w_m[3], const float f_m[3], float dt);
void InsEkf_SetFly(InsEkf_t *e, uint8_t fly);
void InsEkf_AddGapNoise(InsEkf_t *e, float dt);
uint8_t InsEkf_Eval(const InsEkf_t *e, uint8_t kind, const float *z, float y[3], float H[3][INS_N], float r[3]);
uint8_t InsEkf_Fuse(InsEkf_t *e, uint8_t kind, const float *z, InsUpd_t out[3]);
void InsEkf_ResetFor(InsEkf_t *e, uint8_t kind, const float *z);
void InsEkf_Sigma(const InsEkf_t *e, float out[INS_N]);

#endif
