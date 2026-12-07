#pragma GCC optimize ("fp-contract=off")
#include "ins_horizon.h"
#include "Lib/quat.h"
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
    h->noaid_ticks = (uint32_t)lroundf(cfg->noaid_s / INS_TICK_S);
}

void InsHz_SetStatG(InsHz_t *h, float g)
{
    h->stat_g = g;
    h->ekf.g_ref = g;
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

uint8_t InsAlign_Still(const InsAlign_t *a, const float w[3], const float f[3])
{
    const float wn = sqrtf(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
    if (!(wn <= INS_ALIGN_GYRO_MAX))
        return 0U;
    if (a->n == 0U)
        return 1U;
    const float fn = sqrtf(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
    return (uint8_t)(fabsf(fn - InsAlign_FNorm(a)) <= INS_ALIGN_ACC_DEV);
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
    for (uint8_t i = 0; i < INS_MEAS_NZ; i++)
        m->z[i] = (i < nz) ? z[i] : 0.0f;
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
 *                     GRAVITY ACCUMULATOR
 * ============================================================ */
static void grav_push(InsHz_t *h, uint32_t t, const float f[3])
{
    if (h->grav_n == 0U)
    {
        h->grav_t0 = t;
        h->grav_dsum = 0U;
        h->grav_sf[0] = h->grav_sf[1] = h->grav_sf[2] = 0.0;
    }
    h->grav_dsum += t - h->grav_t0;
    for (int i = 0; i < 3; i++)
        h->grav_sf[i] += (double)f[i];
    h->grav_n++;
    if (h->grav_n < INS_GRAV_N)
        return;
    const float z[3] = { (float)(h->grav_sf[0] / (double)INS_GRAV_N),
                         (float)(h->grav_sf[1] / (double)INS_GRAV_N),
                         (float)(h->grav_sf[2] / (double)INS_GRAV_N) };
    h->grav_n = 0U;
    InsHz_PushMeas(h, INS_GRAV, h->grav_t0 + h->grav_dsum / INS_GRAV_N, z, 3U);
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
    InsEkf_SetFly(e, (uint8_t)((s->mo & INS_MO_OFF) == 0U));
    e->gnd = (uint8_t)((s->mo & (INS_MO_OFF | INS_MO_GND)) != 0U);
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
    e->noaid = (uint8_t)(!h->has_aid || tdiff(s->t, h->t_aid) > (int32_t)h->noaid_ticks);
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
            if (m->kind == INS_TOF && e->gnd && e->fly && e->cfg->use_zupt && m->z[0] < e->cfg->tof_gnd_max)
            {
                const float zg[3] = { e->cfg->sig_zupt_gnd, 0.0f, 0.0f };
                const uint8_t ng = InsEkf_Fuse(e, INS_ZUPT, zg, u);
                if (h->on_upd != NULL && ng > 0U)
                    h->on_upd(h->cb_ctx, h->t_cur, u, ng);
            }
            const uint8_t n = InsEkf_Fuse(e, m->kind, m->z, u);
            if (m->kind == INS_GV && n == 3U && u[0].accepted && u[1].accepted && u[2].accepted)
            {
                h->t_aid = h->t_cur;
                h->has_aid = 1U;
            }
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
void InsHz_PushImu(InsHz_t *h, uint32_t t, const float w[3], const float f[3], uint8_t mo)
{
    if (h->use_stat)
        stat_push(h, t, w, f, (uint8_t)(mo & INS_MO_OFF));
    if (h->ekf.cfg->use_grav)
        grav_push(h, t, f);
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
    s->mo = mo;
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

void InsHz_PushGps(InsHz_t *h, uint32_t t_rx, int32_t lat_e7, int32_t lon_e7, int32_t hmsl_mm, const float vel[3],
                   float s_acc, float h_acc)
{
    const uint32_t t_meas = t_rx - h->gps_delay;
    if (!h->has_origin)
        InsHz_SetOrigin(h, lat_e7, lon_e7, hmsl_mm);
    const float gv[4] = { vel[0], vel[1], vel[2], s_acc };
    const float gp[4] = { (float)(lat_e7 - h->lat0) * h->k_n,
                          (float)(lon_e7 - h->lon0) * h->k_e,
                          -(float)(hmsl_mm - h->h0) * 1e-3f, h_acc };
    InsHz_PushMeas(h, INS_GV, t_meas, gv, 4U);
    InsHz_PushMeas(h, INS_GP, t_meas, gp, 4U);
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

void InsHz_PushMag(InsHz_t *h, uint32_t t, const float m[3], float motor)
{
    const float z[4] = { m[0], m[1], m[2], motor };
    InsHz_PushMeas(h, INS_MAG, t, z, 4U);
}

void InsHz_PushTof(InsHz_t *h, uint32_t t, float dist_m, float sig_m)
{
    const float z[2] = { dist_m, sig_m };
    InsHz_PushMeas(h, INS_TOF, t, z, 2U);
}

/* ============================================================
 *                       CHECKPOINT
 * ============================================================ */
typedef struct {
    uint8_t *b;
    const uint8_t *rb;
    uint32_t n;
    uint32_t cap;
    uint8_t ok;
} InsSer_t;

static void ser_put(InsSer_t *s, const void *p, uint32_t k)
{
    if (!s->ok || s->n + k > s->cap)
    {
        s->ok = 0U;
        return;
    }
    memcpy(&s->b[s->n], p, k);
    s->n += k;
}

static void ser_get(InsSer_t *s, void *p, uint32_t k)
{
    if (!s->ok || s->n + k > s->cap)
    {
        s->ok = 0U;
        memset(p, 0, k);
        return;
    }
    memcpy(p, &s->rb[s->n], k);
    s->n += k;
}

static void ser_u8(InsSer_t *s, uint8_t v) { ser_put(s, &v, 1U); }
static void ser_u32(InsSer_t *s, uint32_t v) { ser_put(s, &v, 4U); }
static uint8_t get_u8(InsSer_t *s) { uint8_t v; ser_get(s, &v, 1U); return v; }
static uint32_t get_u32(InsSer_t *s) { uint32_t v; ser_get(s, &v, 4U); return v; }

uint32_t InsHz_CkptSave(const InsHz_t *h, uint8_t *buf, uint32_t cap)
{
    if (h->busy)
        return 0U;
    InsSer_t s = { .b = buf, .rb = NULL, .n = 0U, .cap = cap, .ok = 1U };
    const InsEkf_t *e = &h->ekf;
    ser_u32(&s, h->t_ekf);
    ser_u8(&s, h->has_t);
    ser_put(&s, &e->x, sizeof(e->x));
    for (int i = 0; i < INS_N; i++)
        ser_put(&s, &e->P[i][i], (uint32_t)(INS_N - i) * sizeof(float));
    ser_put(&s, e->reject_run, sizeof(e->reject_run));
    ser_put(&s, e->omega_m, sizeof(e->omega_m));
    ser_put(&s, &e->p_d_gnd, sizeof(float));
    ser_u8(&s, e->has_gnd);
    ser_u8(&s, e->has_duty);
    ser_put(&s, &e->duty, sizeof(float));
    ser_u32(&s, e->n_reset);

    ser_u8(&s, (uint8_t)h->imu_n);
    ser_u32(&s, (h->imu_n > 0U) ? h->imu[h->imu_head].t : 0U);
    ser_u32(&s, (h->imu_n > 0U) ? h->imu[(h->imu_head + h->imu_n - 1U) % INS_IMU_BUF].t : 0U);
    ser_u8(&s, (uint8_t)h->nq);
    for (uint32_t i = 0; i < h->nq; i++)
    {
        ser_u8(&s, h->q[i].kind);
        ser_u32(&s, h->q[i].t);
        ser_put(&s, h->q[i].z, sizeof(h->q[i].z));
    }
    ser_u8(&s, (uint8_t)h->baro_n);
    for (uint32_t i = 0; i < h->baro_n; i++)
    {
        ser_u32(&s, h->baro_t[i]);
        ser_put(&s, &h->baro_p[i], sizeof(float));
    }
    ser_put(&s, &h->p0_baro, sizeof(float));
    ser_u8(&s, h->has_p0);
    ser_u8(&s, h->has_origin);
    ser_put(&s, &h->lat0, sizeof(int32_t));
    ser_put(&s, &h->lon0, sizeof(int32_t));
    ser_put(&s, &h->h0, sizeof(int32_t));
    ser_put(&s, &h->k_n, sizeof(float));
    ser_put(&s, &h->k_e, sizeof(float));

    const InsStat_t *st = &h->stat;
    ser_u32(&s, st->n);
    ser_put(&s, st->sw, sizeof(st->sw));
    ser_put(&s, st->sww, sizeof(st->sww));
    ser_put(&s, st->sf, sizeof(st->sf));
    ser_put(&s, st->zaru_sum, sizeof(st->zaru_sum));
    ser_u32(&s, st->zaru_n);
    ser_u32(&s, st->zaru_blocks);
    ser_u8(&s, st->stationary);
    ser_u8(&s, h->use_stat);
    ser_put(&s, &h->stat_g, sizeof(float));
    ser_u32(&s, h->imu_overflow);
    ser_u32(&s, h->q_overflow);
    ser_u8(&s, e->noaid);
    ser_put(&s, &e->g_ref, sizeof(float));
    ser_u8(&s, h->has_aid);
    ser_u32(&s, h->t_aid);
    ser_u32(&s, h->grav_n);
    ser_u32(&s, h->grav_t0);
    ser_u32(&s, h->grav_dsum);
    ser_put(&s, h->grav_sf, sizeof(h->grav_sf));
    return s.ok ? s.n : 0U;
}

uint8_t InsHz_CkptLoad(InsHz_t *h, const InsCfg_t *cfg, const uint8_t *buf, uint32_t n,
                       const InsImu_t *imu, uint32_t n_imu)
{
    InsSer_t s = { .b = NULL, .rb = buf, .n = 0U, .cap = n, .ok = 1U };
    const uint32_t t_ekf = get_u32(&s);
    const uint8_t has_t = get_u8(&s);
    InsNom_t x;
    ser_get(&s, &x, sizeof(x));
    float zero[INS_N];
    memset(zero, 0, sizeof(zero));
    InsHz_Init(h, cfg, &x, zero);
    h->t_ekf = t_ekf;
    h->has_t = has_t;
    InsEkf_t *e = &h->ekf;
    for (int i = 0; i < INS_N; i++)
    {
        ser_get(&s, &e->P[i][i], (uint32_t)(INS_N - i) * sizeof(float));
        for (int j = i + 1; j < INS_N; j++)
            e->P[j][i] = e->P[i][j];
    }
    ser_get(&s, e->reject_run, sizeof(e->reject_run));
    ser_get(&s, e->omega_m, sizeof(e->omega_m));
    ser_get(&s, &e->p_d_gnd, sizeof(float));
    e->has_gnd = get_u8(&s);
    e->has_duty = get_u8(&s);
    ser_get(&s, &e->duty, sizeof(float));
    e->n_reset = get_u32(&s);

    const uint32_t imu_n = get_u8(&s);
    const uint32_t imu_t0 = get_u32(&s);
    const uint32_t imu_t1 = get_u32(&s);
    if (n_imu != imu_n || n_imu > INS_IMU_BUF)
        return 0U;
    if (n_imu > 0U && (imu[0].t != imu_t0 || imu[n_imu - 1U].t != imu_t1))
        return 0U;
    for (uint32_t i = 0; i < n_imu; i++)
        h->imu[i] = imu[i];
    h->imu_head = 0U;
    h->imu_n = n_imu;

    h->nq = get_u8(&s);
    if (h->nq > INS_MEAS_Q)
        return 0U;
    for (uint32_t i = 0; i < h->nq; i++)
    {
        h->q[i].kind = get_u8(&s);
        h->q[i].t = get_u32(&s);
        ser_get(&s, h->q[i].z, sizeof(h->q[i].z));
    }
    h->baro_n = get_u8(&s);
    if (h->baro_n >= INS_BARO_AVG_N)
        return 0U;
    for (uint32_t i = 0; i < h->baro_n; i++)
    {
        h->baro_t[i] = get_u32(&s);
        ser_get(&s, &h->baro_p[i], sizeof(float));
    }
    ser_get(&s, &h->p0_baro, sizeof(float));
    h->has_p0 = get_u8(&s);
    h->has_origin = get_u8(&s);
    ser_get(&s, &h->lat0, sizeof(int32_t));
    ser_get(&s, &h->lon0, sizeof(int32_t));
    ser_get(&s, &h->h0, sizeof(int32_t));
    ser_get(&s, &h->k_n, sizeof(float));
    ser_get(&s, &h->k_e, sizeof(float));

    InsStat_t *st = &h->stat;
    st->n = get_u32(&s);
    ser_get(&s, st->sw, sizeof(st->sw));
    ser_get(&s, st->sww, sizeof(st->sww));
    ser_get(&s, st->sf, sizeof(st->sf));
    ser_get(&s, st->zaru_sum, sizeof(st->zaru_sum));
    st->zaru_n = get_u32(&s);
    st->zaru_blocks = get_u32(&s);
    st->stationary = get_u8(&s);
    h->use_stat = get_u8(&s);
    ser_get(&s, &h->stat_g, sizeof(float));
    h->imu_overflow = get_u32(&s);
    h->q_overflow = get_u32(&s);
    e->noaid = get_u8(&s);
    ser_get(&s, &e->g_ref, sizeof(float));
    h->has_aid = get_u8(&s);
    h->t_aid = get_u32(&s);
    h->grav_n = get_u32(&s);
    h->grav_t0 = get_u32(&s);
    h->grav_dsum = get_u32(&s);
    ser_get(&s, h->grav_sf, sizeof(h->grav_sf));
    return (uint8_t)(s.ok && s.n == n);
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
