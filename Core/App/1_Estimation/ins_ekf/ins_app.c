#include "ins_app.h"
#include "6_Runtime/timebase.h"
#include "RF24/telem_blocks.h"
#include "5_Supervisor/fault_report.h"
#include <string.h>
#include <math.h>

/* ============================================================
 *                          STATE
 * ============================================================ */
static InsCfg_t g_cfg;
static InsHz_t g_hz;
static InsAlign_t g_align;
static InsAppStatus_t g_st;
static uint16_t g_cfg_crc;
static uint8_t g_alt_want = INS_APP_DEFAULT_ALT;

static float g_gyro_sum[3];
static uint32_t g_gyro_n;

static uint8_t g_ck_buf[INS_APP_CKPT_BUF];
static uint32_t g_ck_len;
static uint32_t g_ck_off;
static uint8_t g_ck_id;
static uint8_t g_ck_req;
static uint8_t g_ck_has_last;
static uint32_t g_ck_last_t;

/* ============================================================
 *                         HELPERS
 * ============================================================ */
static float quant(float v, double scale)
{
    float s = v * (float)scale;
    if (s > 32767.0f) s = 32767.0f;
    if (s < -32768.0f) s = -32768.0f;
    return (float)((double)(int16_t)s / scale);
}

static int32_t vel_mm(int32_t v, uint8_t qn)
{
    if (qn)
    {
        if (v > 32767) return 32767;
        if (v < -32768) return -32768;
    }
    return v;
}

static uint8_t use_kind(uint8_t kind)
{
    return (uint8_t)((g_st.use_mask >> kind) & 1U);
}

static uint8_t running(void)
{
    return (uint8_t)(g_st.state == INS_ST_RUN);
}

static uint8_t started(uint32_t t01)
{
    return (uint8_t)(running() && (int32_t)(t01 - g_st.t_align1) > (int32_t)INS_APP_START_MARGIN);
}

static uint16_t crc_bytes(uint16_t crc, const void *p, uint32_t n)
{
    const uint8_t *b = (const uint8_t *)p;
    for (uint32_t i = 0; i < n; i++)
        crc = (uint16_t)(crc * 31U + b[i]);
    return crc;
}

static void apply_use_mask(void)
{
    g_cfg.use_gv = use_kind(INS_GV);
    g_cfg.use_gp = use_kind(INS_GP);
    g_cfg.use_baro = use_kind(INS_BARO);
    g_cfg.use_tof = use_kind(INS_TOF);
    g_cfg.use_mag = use_kind(INS_MAG);
    g_cfg.use_zupt = use_kind(INS_ZUPT);
    g_cfg.use_zaru = use_kind(INS_ZARU);
    g_cfg.use_bgps = (uint8_t)((g_st.use_mask & INS_USE_BGPS) != 0U);
    g_cfg.use_bbaro = (uint8_t)((g_st.use_mask & INS_USE_BBARO) != 0U);
    g_cfg.use_grav = (uint8_t)((g_st.use_mask & INS_USE_GRAV) != 0U);
    g_cfg_crc = crc_bytes(0U, &g_cfg, sizeof(g_cfg));
}

static void set_nav_mask(uint16_t mask)
{
    g_st.use_mask_cmd = mask;
    g_st.use_mask = mask;
    g_st.nav_gps = (uint8_t)((mask & INS_USE_GPS_MEAS) != 0U);
    g_st.nav_fallback = 0U;
    apply_use_mask();
}

static void nav_service(uint32_t t01, uint8_t motors_off)
{
    if (motors_off)
    {
        if (g_st.nav_fallback)
            set_nav_mask(g_st.use_mask_cmd);
        return;
    }
    if (!g_st.nav_gps || g_st.nav_fallback || !running())
        return;
    const int32_t age = (int32_t)(t01 - g_st.t_gps_good);
    const uint32_t lost = g_st.has_gps_good ? ((age > 0) ? (uint32_t)age : 0U) : 0xFFFFFFFFU;
    if (lost <= INS_APP_GPS_LOST_T01)
        return;
    g_st.use_mask = (uint16_t)(g_st.use_mask_cmd & (uint16_t)~INS_USE_GPS_MEAS);
    g_st.nav_fallback = 1U;
    g_st.n_fallback++;
    apply_use_mask();
    Fault_Report(FAULT_GPS_LINK, DRV_ERR_STALE,
                 FAULT_DET_GPS_NAV_FALLBACK | ((lost / 10U > 0xFFFFU) ? 0xFFFFU : lost / 10U));
}

static void start_align(void)
{
    InsAlign_Reset(&g_align);
    g_st.state = ((g_st.flags & INS_FLAG_ENABLE) != 0U) ? INS_ST_ALIGN : INS_ST_OFF;
    g_st.align_n = 0U;
    g_st.flags &= (uint8_t)~(INS_FLAG_HAS_MAG | INS_FLAG_NAN | INS_FLAG_NOAID);
    g_st.run_id++;
    memset(g_st.t_in, 0, sizeof(g_st.t_in));
    g_ck_len = 0U;
    g_ck_off = 0U;
    g_ck_has_last = 0U;
}

static void ck_take(void)
{
    if (g_ck_len != 0U || g_hz.busy || !g_hz.has_t)
        return;
    if (g_ck_has_last && (g_hz.t_ekf - g_ck_last_t) < INS_APP_CKPT_PERIOD)
        return;
    uint8_t *b = g_ck_buf;
    const uint32_t n = InsHz_CkptSave(&g_hz, &b[INS_APP_CKPT_HDR], INS_CKPT_MAX);
    if (n == 0U)
        return;
    const uint16_t len = (uint16_t)(INS_APP_CKPT_HDR + n + 2U);
    b[0] = (uint8_t)(len & 0xFFU);
    b[1] = (uint8_t)(len >> 8);
    b[2] = INS_CKPT_VER;
    b[3] = g_st.run_id;
    memcpy(&b[4], &g_cfg_crc, 2U);
    memcpy(&b[6], &g_st.use_mask, 2U);
    b[8] = g_st.flags;
    memcpy(&b[9], g_st.t_in, sizeof(g_st.t_in));
    const uint16_t crc = crc_bytes(0U, b, (uint32_t)len - 2U);
    memcpy(&b[len - 2U], &crc, 2U);
    g_ck_len = len;
    g_ck_off = 0U;
    g_ck_id++;
    g_ck_req = 0U;
    g_ck_has_last = 1U;
    g_ck_last_t = g_hz.t_ekf;
    g_st.n_ckpt++;
}

static void on_upd(void *ctx, uint32_t t, const InsUpd_t *u, uint8_t n)
{
    (void)ctx;
    TelemBlocks_OnInsUpd(t, u, n, g_hz.ekf.reject_run);
}

static uint8_t state_finite(const InsEkf_t *e)
{
    float s = e->x.q[0] + e->x.p[0] + e->x.p[1] + e->x.p[2] + e->x.v[0] + e->x.v[1] + e->x.v[2];
    for (int i = 0; i < INS_N; i++)
        s += e->P[i][i];
    return (uint8_t)isfinite(s);
}

/* ============================================================
 *                        CONTROL
 * ============================================================ */
void InsApp_Init(void)
{
    static uint8_t configured = 0U;
    if (configured == 0U)
    {
        memset(&g_st, 0, sizeof(g_st));
        InsCfg_Default(&g_cfg);
        set_nav_mask(INS_APP_BOOT_MASK);
        g_st.flags = (uint8_t)((INS_APP_DEFAULT_QUANT ? INS_FLAG_QUANT : 0U) |
                               (INS_APP_DEFAULT_ENABLE ? INS_FLAG_ENABLE : 0U) |
                               (INS_APP_DEFAULT_CTRL ? 0U : INS_FLAG_CF_ONLY));
        g_st.last_gps_count = 0xFFFFFFFFU;
        configured = 1U;
    }
    g_gyro_n = 0U;
    g_gyro_sum[0] = g_gyro_sum[1] = g_gyro_sum[2] = 0.0f;
    start_align();
}

uint8_t InsApp_Command(uint16_t use_mask, uint16_t flags)
{
    g_st.flags = (uint8_t)(((flags & INS_EG_FLAG_QUANT) ? INS_FLAG_QUANT : 0U) |
                           ((flags & INS_EG_FLAG_ENABLE) ? INS_FLAG_ENABLE : 0U) |
                           (g_st.flags & (INS_FLAG_CTRL | INS_FLAG_CF_ONLY)));
    g_alt_want = (uint8_t)((flags & INS_EG_FLAG_ALT) != 0U);
    set_nav_mask((uint16_t)(use_mask & (INS_USE_ALL_MEAS | INS_USE_BGPS | INS_USE_BBARO | INS_USE_GRAV)));
    start_align();
    return 1U;
}

void InsApp_Restart(void)
{
    start_align();
}

void InsApp_RcSelect(uint8_t cf_only, uint8_t gps_ok, uint8_t nav_auto)
{
    if (cf_only != 0U)
        g_st.flags |= INS_FLAG_CF_ONLY;
    else
        g_st.flags &= (uint8_t)~INS_FLAG_CF_ONLY;

    if (nav_auto == 0U)
        return;
    const uint16_t want = (gps_ok != 0U) ? (uint16_t)(g_st.use_mask_cmd | INS_USE_GPS_MEAS)
                                         : (uint16_t)(g_st.use_mask_cmd & (uint16_t)~INS_USE_GPS_MEAS);
    if (want != g_st.use_mask_cmd)
        set_nav_mask(want);
}

/* ============================================================
 *                         INPUTS
 * ============================================================ */
void InsApp_OnGyro(const IMU_Data_t *imu)
{
    g_gyro_sum[0] += imu->gx;
    g_gyro_sum[1] += imu->gy;
    g_gyro_sum[2] += imu->gz;
    g_gyro_n++;
}

void InsApp_OnAccel(const IMU_Data_t *imu, uint32_t t01, uint8_t motors_off, uint8_t on_ground, float gyro_mean[3])
{
    const float n = (g_gyro_n > 0U) ? (float)g_gyro_n : 1.0f;
    gyro_mean[0] = g_gyro_sum[0] / n;
    gyro_mean[1] = g_gyro_sum[1] / n;
    gyro_mean[2] = g_gyro_sum[2] / n;
    g_gyro_sum[0] = g_gyro_sum[1] = g_gyro_sum[2] = 0.0f;
    g_gyro_n = 0U;

    if (motors_off)
        g_st.flags |= INS_FLAG_MOTORS_OFF;
    else
        g_st.flags &= (uint8_t)~INS_FLAG_MOTORS_OFF;
    if (g_st.state == INS_ST_OFF)
        return;
    nav_service(t01, motors_off);

    float w[3], f[3];
    if ((g_st.flags & INS_FLAG_QUANT) != 0U)
    {
        w[0] = quant(gyro_mean[0], INS_APP_GYRO_SCALE);
        w[1] = quant(gyro_mean[1], INS_APP_GYRO_SCALE);
        w[2] = quant(gyro_mean[2], INS_APP_GYRO_SCALE);
        f[0] = -quant(imu->ax, INS_APP_ACC_SCALE);
        f[1] = -quant(imu->ay, INS_APP_ACC_SCALE);
        f[2] = -quant(imu->az, INS_APP_ACC_SCALE);
    }
    else
    {
        w[0] = gyro_mean[0]; w[1] = gyro_mean[1]; w[2] = gyro_mean[2];
        f[0] = -imu->ax; f[1] = -imu->ay; f[2] = -imu->az;
    }
    g_st.t_last_imu = t01;

    if (g_st.state == INS_ST_ALIGN)
    {
        const uint32_t c0 = Timebase_Cycles();
        if (!motors_off || !InsAlign_Still(&g_align, w, f))
        {
            InsAlign_Reset(&g_align);
            g_st.align_n = 0U;
            return;
        }
        if (g_st.align_n == 0U)
            g_st.t_align0 = t01;
        InsAlign_PushImu(&g_align, w, f);
        g_st.align_n++;
        g_st.t_align1 = t01;
        if (g_st.align_n >= INS_APP_ALIGN_N)
        {
            InsNom_t x0;
            float p0[INS_N];
            const uint8_t r = InsAlign_Finish(&g_align, &g_cfg, g_cfg.use_mag, &x0, p0);
            if (r == 0U)
            {
                start_align();
                return;
            }
            if (r == 2U)
                g_st.flags |= INS_FLAG_HAS_MAG;
            InsHz_Init(&g_hz, &g_cfg, &x0, p0);
            g_hz.on_upd = on_upd;
            g_hz.deferred = 1U;
            InsHz_SetStatG(&g_hz, InsAlign_FNorm(&g_align));
            g_st.state = INS_ST_RUN;
            g_st.align_cyc = Timebase_Cycles() - c0;
        }
        return;
    }
    g_st.t_in[INS_IN_IMU] = t01;
    InsHz_PushImu(&g_hz, t01, w, f,
                  (uint8_t)((motors_off ? INS_MO_OFF : 0U) | (on_ground ? INS_MO_GND : 0U)));
}

uint8_t InsApp_Service(void)
{
    if (!running())
        return 0U;
    if (g_ck_req)
        ck_take();
    const uint32_t c0 = Timebase_Cycles();
    const uint8_t more = InsHz_Service(&g_hz);
    const uint32_t dc = Timebase_Cycles() - c0;
    if (more)
    {
        g_st.n_service++;
        g_st.cpu_last_cyc = dc;
        if (dc > g_st.cpu_max_cyc)
            g_st.cpu_max_cyc = dc;
        if (state_finite(&g_hz.ekf) == 0U)
        {
            g_st.n_nan++;
            g_st.flags |= INS_FLAG_NAN;
            start_align();
            return 0U;
        }
        if (g_hz.ekf.noaid)
            g_st.flags |= INS_FLAG_NOAID;
        else
            g_st.flags &= (uint8_t)~INS_FLAG_NOAID;
    }
    return more;
}

uint8_t InsApp_Busy(void)
{
    return (uint8_t)(running() && g_hz.busy);
}

void InsApp_SetCtrlActive(uint8_t on)
{
    if (on)
        g_st.flags |= INS_FLAG_CTRL;
    else
        g_st.flags &= (uint8_t)~INS_FLAG_CTRL;
}

uint8_t InsApp_AltWanted(void)
{
    return g_alt_want;
}

uint8_t InsApp_NavGps(void)
{
    return (uint8_t)(g_st.nav_gps && !g_st.nav_fallback);
}

uint8_t InsApp_NavFallback(void)
{
    return g_st.nav_fallback;
}

void InsApp_OnMag(const IMU_Data_t *imu, uint32_t t01, float duty, float vbat)
{
    if (!use_kind(INS_MAG) || g_st.state == INS_ST_OFF)
        return;
    float m[3];
    if ((g_st.flags & INS_FLAG_QUANT) != 0U)
    {
        m[0] = quant(imu->mx, INS_APP_MAG_SCALE);
        m[1] = quant(imu->my, INS_APP_MAG_SCALE);
        m[2] = quant(imu->mz, INS_APP_MAG_SCALE);
    }
    else
    {
        m[0] = imu->mx; m[1] = imu->my; m[2] = imu->mz;
    }
    if (g_st.state == INS_ST_ALIGN)
    {
        if (g_st.align_n > 0U)
            InsAlign_PushMag(&g_align, m);
        return;
    }
    g_st.t_in[INS_IN_MAG] = t01;
    InsHz_PushMag(&g_hz, t01, m, InsEkf_MagMotor(duty, vbat));
}

void InsApp_OnBaro(float pressure_pa, uint32_t t01)
{
    if (!use_kind(INS_BARO) || !started(t01))
        return;
    g_st.t_in[INS_IN_BARO] = t01;
    InsHz_PushBaro(&g_hz, t01, pressure_pa);
}

void InsApp_OnGps(const GPS_Data_t *g, uint32_t t01)
{
    if (g->update_count == g_st.last_gps_count)
        return;
    g_st.last_gps_count = g->update_count;
    if ((g->fix_type >= 3U) && (g->fix_ok != 0U))
    {
        g_st.t_gps_good = t01;
        g_st.has_gps_good = 1U;
    }
    if (!started(t01) || !(use_kind(INS_GV) || use_kind(INS_GP)))
        return;
    if ((g->fix_type < 3U) || (g->fix_ok == 0U))
        return;
    const uint8_t qn = (uint8_t)((g_st.flags & INS_FLAG_QUANT) != 0U);
    const float v[3] = { (float)((double)vel_mm(g->vel_n_mm_s, qn) * 1e-3),
                         (float)((double)vel_mm(g->vel_e_mm_s, qn) * 1e-3),
                         (float)((double)vel_mm(g->vel_d_mm_s, qn) * 1e-3) };
    g_st.t_in[INS_IN_GPS] = t01;
    InsHz_PushGps(&g_hz, t01, g->lat_e7, g->lon_e7, g->hmsl_mm, v,
                  (float)g->s_acc_mm_s * 1e-3f, (float)g->h_acc_mm * 1e-3f);
}

void InsApp_OnTof(int16_t distance_mm, uint16_t sigma_x10, uint8_t valid, uint32_t t01)
{
    if (!valid || !use_kind(INS_TOF) || !started(t01))
        return;
    g_st.t_in[INS_IN_TOF] = t01;
    InsHz_PushTof(&g_hz, t01, (float)((double)distance_mm * 1e-3), (float)((double)sigma_x10 * 1e-4));
}

/* ============================================================
 *                       CHECKPOINT
 * ============================================================ */
uint8_t InsApp_CkptChunk(uint8_t *id, uint8_t *idx, uint16_t *t01, uint8_t data[INS_APP_CKPT_CHUNK])
{
    if (g_ck_len == 0U || g_ck_off >= g_ck_len)
    {
        g_ck_len = 0U;
        g_ck_req = (uint8_t)running();
        return 0U;
    }
    const uint32_t k = (g_ck_len - g_ck_off < INS_APP_CKPT_CHUNK) ? (g_ck_len - g_ck_off) : INS_APP_CKPT_CHUNK;
    memset(data, 0, INS_APP_CKPT_CHUNK);
    memcpy(data, &g_ck_buf[g_ck_off], k);
    *id = g_ck_id;
    *idx = (uint8_t)(g_ck_off / INS_APP_CKPT_CHUNK);
    *t01 = (uint16_t)g_ck_last_t;
    return 1U;
}

void InsApp_CkptAck(void)
{
    if (g_ck_len == 0U)
        return;
    g_ck_off += INS_APP_CKPT_CHUNK;
    if (g_ck_off >= g_ck_len)
    {
        g_ck_len = 0U;
        g_ck_off = 0U;
    }
}

/* ============================================================
 *                         ACCESS
 * ============================================================ */
const InsAppStatus_t *InsApp_Status(void)
{
    return &g_st;
}

const InsHz_t *InsApp_Horizon(void)
{
    return &g_hz;
}

const InsCfg_t *InsApp_Cfg(void)
{
    return &g_cfg;
}

uint16_t InsApp_CfgCrc(void)
{
    return g_cfg_crc;
}
