#include "ins_horizon.h"
#include "ins_quat.h"
#include <string.h>
#include <math.h>

/* ============================================================
 *                          INIT
 * ============================================================ */
static void finish_step(InsHz_t *h);

void InsHz_Init(InsHz_t *h, const InsCfg_t *cfg, const InsNom_t *x0, const float p0_diag[INS_N])
{
    memset(h, 0, sizeof(*h));
    InsEkf_Init(&h->ekf, cfg, x0, p0_diag);
    h->gps_delay = (uint32_t)lroundf(cfg->gps_delay_s / INS_TICK_S);
    h->lag = h->gps_delay + INS_LAG_MARGIN_TICKS;
    h->use_stat = (uint8_t)(cfg->use_zupt || cfg->use_zaru);
    h->stat_g = cfg->g;
}

void InsHz_SetStatG(InsHz_t *h, float g)
{
    h->stat_g = g;
}

/* ============================================================
 *              STATIC ALIGN (PYTHON TWIN: init.py)
 * ============================================================ */
void InsAlign_Reset(InsAlign_t *a)
{
    memset(a, 0, sizeof(*a));
}

void InsAlign_PushImu(InsAlign_t *a, const float w[3], const float f[3])
{
    for (int i = 0; i < 3; i++)
    {
        a->sw[i] += (double)w[i];
        a->sf[i] += (double)f[i];
    }
    a->n++;
}

void InsAlign_PushMag(InsAlign_t *a, const float m[3])
{
    for (int i = 0; i < 3; i++)
        a->sm[i] += (double)m[i];
    a->n_mag++;
}

float InsAlign_FNorm(const InsAlign_t *a)
{
    if (a->n == 0U)
        return 0.0f;
    const double n = (double)a->n;
    const double f0 = a->sf[0] / n, f1 = a->sf[1] / n, f2 = a->sf[2] / n;
    return (float)sqrt(f0 * f0 + f1 * f1 + f2 * f2);
}

uint8_t InsAlign_Finish(const InsAlign_t *a, const InsCfg_t *cfg, uint8_t use_mag, InsNom_t *x0, float p0_diag[INS_N])
{
    if (a->n == 0U)
        return 0U;
    const double n = (double)a->n;
    const double fb[3] = { a->sf[0] / n, a->sf[1] / n, a->sf[2] / n };
    const double g = sqrt(fb[0] * fb[0] + fb[1] * fb[1] + fb[2] * fb[2]);
    if (!(g > 1.0))
        return 0U;
    double s = fb[0] / g;
    if (s > 1.0) s = 1.0;
    if (s < -1.0) s = -1.0;
    const float pitch = (float)asin(s);
    const float roll = (float)atan2(-fb[1], -fb[2]);
    float yaw = 0.0f;
    const uint8_t has_mag = (uint8_t)(use_mag && a->n_mag > 0U);
    if (has_mag)
    {
        const double nm = (double)a->n_mag;
        const float m[3] = { (float)(a->sm[0] / nm), (float)(a->sm[1] / nm), (float)(a->sm[2] / nm) };
        yaw = ins_wrap_pi(ins_mag_yaw(m, roll, pitch, cfg->mag_decl));
    }
    memset(x0, 0, sizeof(*x0));
    ins_euler_to_q(roll, pitch, yaw, x0->q);
    for (int i = 0; i < 3; i++)
        x0->bg[i] = (float)(a->sw[i] / n);
    float R[3][3];
    ins_qrot(x0->q, R);
    ins_mat_vec(R, cfg->r_b, x0->p);
    for (int i = 0; i < 3; i++)
        x0->p[i] = -x0->p[i];
    InsCfg_P0Diag(cfg, has_mag, p0_diag);
    return (uint8_t)(1U + has_mag);
}

static int32_t tdiff(uint32_t a, uint32_t b)
{
    return (int32_t)(a - b);
}

/* ============================================================
 *                       MEAS QUEUE
 * ============================================================ */
void InsHz_PushMeas(InsHz_t *h, uint8_t kind, uint32_t t_meas, const float *z, uint8_t nz)
{
    if (h->nq >= INS_MEAS_Q)
    {
        finish_step(h);
        memmove(&h->q[0], &h->q[1], sizeof(InsMeasItem_t) * (INS_MEAS_Q - 1U));
        h->nq--;
        h->q_overflow++;
    }
    InsMeasItem_t *m = &h->q[h->nq++];
    m->kind = kind;
    m->t = t_meas;
    m->z[0] = m->z[1] = m->z[2] = 0.0f;
    for (uint8_t i = 0; i < nz && i < 3U; i++)
        m->z[i] = z[i];
}

/* ============================================================
 *                    STATIONARY DETECTOR
 * ============================================================ */
static void stat_reset_block(InsStat_t *s)
{
    s->n = 0U;
    for (int i = 0; i < 3; i++)
        s->sw[i] = s->sww[i] = s->sf[i] = 0.0;
}

static void stat_push(InsHz_t *h, uint32_t t, const float w[3], const float f[3], uint8_t motors_off)
{
    InsStat_t *s = &h->stat;
    const InsCfg_t *cfg = h->ekf.cfg;
    s->n++;
    for (int i = 0; i < 3; i++)
    {
        s->sw[i] += (double)w[i];
        s->sww[i] += (double)w[i] * (double)w[i];
        s->sf[i] += (double)f[i];
    }
    if (s->n < INS_STAT_N)
        return;
    const double n = (double)s->n;
    const double lim = (double)INS_STAT_GYRO_STD * (double)INS_STAT_GYRO_STD;
    uint8_t ok = motors_off ? 1U : 0U;
    double ff = 0.0;
    for (int i = 0; i < 3; i++)
    {
        const double mean = s->sw[i] / n;
        double var = s->sww[i] / n - mean * mean;
        if (var < 0.0)
            var = 0.0;
        if (!(var < lim))
            ok = 0U;
        const double fm = s->sf[i] / n;
        ff += fm * fm;
    }
    if (!(fabs(sqrt(ff) - (double)h->stat_g) < (double)INS_STAT_ACC_DEV))
        ok = 0U;
    double sw[3] = { s->sw[0], s->sw[1], s->sw[2] };
    stat_reset_block(s);
    s->stationary = ok;
    if (!ok)
    {
        s->zaru_sum[0] = s->zaru_sum[1] = s->zaru_sum[2] = 0.0;
        s->zaru_n = 0U;
        s->zaru_blocks = 0U;
        return;
    }
    if (cfg->use_zupt)
        InsHz_PushMeas(h, INS_ZUPT, t, NULL, 0U);
    for (int i = 0; i < 3; i++)
        s->zaru_sum[i] += sw[i];
    s->zaru_n += INS_STAT_N;
    s->zaru_blocks++;
    if (s->zaru_blocks >= INS_ZARU_BLOCKS)
    {
        if (cfg->use_zaru)
        {
            const float z[3] = { (float)(s->zaru_sum[0] / (double)s->zaru_n),
                                 (float)(s->zaru_sum[1] / (double)s->zaru_n),
                                 (float)(s->zaru_sum[2] / (double)s->zaru_n) };
            InsHz_PushMeas(h, INS_ZARU, t, z, 3U);
        }
        s->zaru_sum[0] = s->zaru_sum[1] = s->zaru_sum[2] = 0.0;
        s->zaru_n = 0U;
        s->zaru_blocks = 0U;
    }
}

/* ============================================================
 *                          STEP
 * ============================================================ */
static void step_end(InsHz_t *h)
{
    uint32_t w = 0U;
    for (uint32_t i = 0; i < h->nq; i++)
        if (i >= h->nq_due || tdiff(h->q[i].t, h->t_cur) > 0)
            h->q[w++] = h->q[i];
    h->nq = w;
    h->busy = 0U;
    if (h->on_step != NULL)
        h->on_step(h->cb_ctx, h->t_cur, &h->ekf);
}

static void step_begin(InsHz_t *h, const InsImu_t *s)
{
    InsEkf_t *e = &h->ekf;
    if (h->has_t)
    {
        int32_t dk = tdiff(s->t, h->t_ekf);
        if (dk > (int32_t)INS_DT_MAX_TICKS)
            dk = (int32_t)INS_DT_MAX_TICKS;
        if (dk > 0)
        {
            const uint32_t n = ((uint32_t)dk + INS_DT_SUB_TICKS - 1U) / INS_DT_SUB_TICKS;
            const float dt = (float)dk * INS_TICK_S;
            const float dts = dt / (float)n;
            for (uint32_t k = 0; k < n; k++)
                InsEkf_Predict(e, s->w, s->f, dts);
            if (dk > (int32_t)INS_GAP_TICKS)
                InsEkf_AddGapNoise(e, dt);
        }
    }
    else
    {
        e->omega_m[0] = s->w[0];
        e->omega_m[1] = s->w[1];
        e->omega_m[2] = s->w[2];
    }
    h->t_ekf = s->t;
    h->has_t = 1U;
    h->t_cur = s->t;
    h->nq_due = h->nq;
    h->fkind = 1U;
    h->fi = 0U;
    h->busy = 1U;
    uint8_t any = 0U;
    for (uint32_t i = 0; i < h->nq; i++)
        if (tdiff(h->q[i].t, s->t) <= 0)
            any = 1U;
    if (!any)
        step_end(h);
}

static void gnd_init(InsEkf_t *e, float dist_m)
{
    float R[3][3];
    const float *rt = e->cfg->r_t;
    ins_qrot(e->x.q, R);
    e->p_d_gnd = e->x.p[2] + R[2][0] * rt[0] + R[2][1] * rt[1] + R[2][2] * rt[2] + dist_m * R[2][2];
    e->has_gnd = 1U;
}

static void step_fuse_one(InsHz_t *h)
{
    InsEkf_t *e = &h->ekf;
    while (h->fkind < INS_N_KIND)
    {
        while (h->fi < h->nq_due)
        {
            const InsMeasItem_t *m = &h->q[h->fi++];
            if (m->kind != h->fkind || tdiff(m->t, h->t_cur) > 0)
                continue;
            if (m->kind == INS_TOF && !e->has_gnd)
                gnd_init(e, m->z[0]);
            InsUpd_t u[3];
            const uint8_t n = InsEkf_Fuse(e, m->kind, m->z, u);
            if (h->on_upd != NULL && n > 0U)
                h->on_upd(h->cb_ctx, h->t_cur, u, n);
            return;
        }
        h->fkind++;
        h->fi = 0U;
    }
    step_end(h);
}

static void finish_step(InsHz_t *h)
{
    while (h->busy)
        step_fuse_one(h);
}

uint8_t InsHz_Service(InsHz_t *h)
{
    if (h->busy)
    {
        step_fuse_one(h);
        return 1U;
    }
    if (h->imu_n == 0U)
        return 0U;
    const uint32_t t_new = h->imu[(h->imu_head + h->imu_n - 1U) % INS_IMU_BUF].t;
    const InsImu_t *s = &h->imu[h->imu_head];
    if (tdiff(t_new, s->t) < (int32_t)h->lag)
        return 0U;
    InsImu_t c = *s;
    h->imu_head = (h->imu_head + 1U) % INS_IMU_BUF;
    h->imu_n--;
    step_begin(h, &c);
    return 1U;
}

/* ============================================================
 *                         INPUTS
 * ============================================================ */
void InsHz_PushImu(InsHz_t *h, uint32_t t, const float w[3], const float f[3], uint8_t motors_off)
{
    if (h->use_stat)
        stat_push(h, t, w, f, motors_off);
    if (h->imu_n >= INS_IMU_BUF)
    {
        finish_step(h);
        InsImu_t c = h->imu[h->imu_head];
        h->imu_head = (h->imu_head + 1U) % INS_IMU_BUF;
        h->imu_n--;
        h->imu_overflow++;
        step_begin(h, &c);
        finish_step(h);
    }
    InsImu_t *s = &h->imu[(h->imu_head + h->imu_n) % INS_IMU_BUF];
    s->t = t;
    for (int i = 0; i < 3; i++)
    {
        s->w[i] = w[i];
        s->f[i] = f[i];
    }
    h->imu_n++;
    if (!h->deferred)
        while (InsHz_Service(h))
        {
        }
}

void InsHz_SetOrigin(InsHz_t *h, int32_t lat_e7, int32_t lon_e7, int32_t hmsl_mm)
{
    const double lat0 = (double)lat_e7 * 1e-7 * 3.14159265358979323846 / 180.0;
    const double s2 = sin(lat0) * sin(lat0);
    const double a = 6378137.0, e2 = 0.00669438;
    const double RN = a / sqrt(1.0 - e2 * s2);
    const double RM = a * (1.0 - e2) / pow(1.0 - e2 * s2, 1.5);
    h->k_n = (float)(RM * 1e-7 * 3.14159265358979323846 / 180.0);
    h->k_e = (float)(RN * cos(lat0) * 1e-7 * 3.14159265358979323846 / 180.0);
    h->lat0 = lat_e7;
    h->lon0 = lon_e7;
    h->h0 = hmsl_mm;
    h->has_origin = 1U;
}

void InsHz_PushGps(InsHz_t *h, uint32_t t_rx, int32_t lat_e7, int32_t lon_e7, int32_t hmsl_mm, const float vel[3])
{
    const uint32_t t_meas = t_rx - h->gps_delay;
    if (!h->has_origin)
        InsHz_SetOrigin(h, lat_e7, lon_e7, hmsl_mm);
    const float ned[3] = { (float)(lat_e7 - h->lat0) * h->k_n,
                           (float)(lon_e7 - h->lon0) * h->k_e,
                           -(float)(hmsl_mm - h->h0) * 1e-3f };
    InsHz_PushMeas(h, INS_GV, t_meas, vel, 3U);
    InsHz_PushMeas(h, INS_GP, t_meas, ned, 3U);
}

float InsHz_BaroAlt(float p, float p0)
{
    return 44330.0f * (1.0f - powf(p / p0, 0.1903f));
}

void InsHz_PushBaro(InsHz_t *h, uint32_t t, float pressure_pa)
{
    h->baro_t[h->baro_n] = t;
    h->baro_p[h->baro_n] = pressure_pa;
    h->baro_n++;
    if (h->baro_n < INS_BARO_AVG_N)
        return;
    uint32_t dsum = 0U;
    float ps = 0.0f;
    for (uint32_t i = 0; i < INS_BARO_AVG_N; i++)
    {
        dsum += h->baro_t[i] - h->baro_t[0];
        ps += h->baro_p[i];
    }
    const uint32_t tm = h->baro_t[0] + dsum / INS_BARO_AVG_N;
    const float p = ps / (float)INS_BARO_AVG_N;
    h->baro_n = 0U;
    if (!h->has_p0)
    {
        h->p0_baro = p;
        h->has_p0 = 1U;
    }
    const float alt = InsHz_BaroAlt(p, h->p0_baro);
    InsHz_PushMeas(h, INS_BARO, tm, &alt, 1U);
}

void InsHz_PushMag(InsHz_t *h, uint32_t t, const float m[3])
{
    InsHz_PushMeas(h, INS_MAG, t, m, 3U);
}

void InsHz_PushTof(InsHz_t *h, uint32_t t, float dist_m)
{
    InsHz_PushMeas(h, INS_TOF, t, &dist_m, 1U);
}

/* ============================================================
 *                    OUTPUT PREDICTOR
 * ============================================================ */
void InsHz_Output(const InsHz_t *h, InsNom_t *out, uint32_t *t_out)
{
    *out = h->ekf.x;
    uint32_t t = h->t_ekf;
    uint8_t has = h->has_t;
    for (uint32_t i = 0; i < h->imu_n; i++)
    {
        const InsImu_t *s = &h->imu[(h->imu_head + i) % INS_IMU_BUF];
        if (has)
        {
            int32_t dk = tdiff(s->t, t);
            if (dk > (int32_t)INS_DT_MAX_TICKS)
                dk = (int32_t)INS_DT_MAX_TICKS;
            if (dk > 0)
                InsEkf_PropagateNominal(h->ekf.cfg, out, s->w, s->f, (float)dk * INS_TICK_S);
        }
        t = s->t;
        has = 1U;
    }
    *t_out = t;
}
