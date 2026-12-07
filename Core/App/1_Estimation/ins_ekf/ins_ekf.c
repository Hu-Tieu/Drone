#pragma GCC optimize ("fp-contract=off")
#include "ins_ekf.h"
#include "Lib/quat.h"
#include <string.h>
#include <math.h>

/* ============================================================
 *                        CONFIG
 * ============================================================ */
#define DEG2RAD (INS_PI / 180.0f)

void InsCfg_Default(InsCfg_t *c)
{
    memset(c, 0, sizeof(*c));
    c->g = 9.78f;
    c->r_b[0] = 0.08f; c->r_b[1] = -0.05f; c->r_b[2] = -0.14f;
    c->r_t[0] = 0.0f; c->r_t[1] = 0.0f; c->r_t[2] = 0.06f;
    c->mag_decl = -1.0f * DEG2RAD;
    c->gps_delay_s = 0.11f;

    c->use_bgps = 1U;
    c->use_bbaro = 1U;
    c->use_gv = 1U;
    c->use_gp = 1U;
    c->use_baro = 1U;
    c->use_tof = 0U;
    c->use_mag = 1U;
    c->use_zupt = 1U;
    c->use_zaru = 1U;
    c->use_grav = 1U;

    c->arw_g[0] = 9.4e-5f;   c->arw_g[1] = 10.3e-5f;  c->arw_g[2] = 8.4e-5f;
    c->vrw_a[0] = 5.8e-2f;   c->vrw_a[1] = 5.35e-2f;  c->vrw_a[2] = 6.3e-2f;
    c->vrw_a_fly[0] = 5.8e-2f; c->vrw_a_fly[1] = 5.35e-2f; c->vrw_a_fly[2] = 6.3e-2f;
    c->rw_bg[0] = 4.8e-5f;   c->rw_bg[1] = 4.8e-5f;   c->rw_bg[2] = 1.9e-6f;
    c->rw_ba[0] = 9e-5f;     c->rw_ba[1] = 9e-5f;     c->rw_ba[2] = 5e-3f;
    c->gm_sig_gps[0] = 1.0f; c->gm_sig_gps[1] = 1.1f; c->gm_sig_gps[2] = 1.8f;
    c->gm_tau_gps[0] = 100.0f; c->gm_tau_gps[1] = 70.0f; c->gm_tau_gps[2] = 96.0f;
    c->rw_bbaro = 0.045f;

    c->sig_gv[0] = 0.070f; c->sig_gv[1] = 0.078f; c->sig_gv[2] = 0.130f;
    c->gv_sacc_k = 0.6f;
    c->gv_sacc0 = 0.2f;
    c->sig_gp_bgps[0] = 0.05f; c->sig_gp_bgps[1] = 0.05f; c->sig_gp_bgps[2] = 0.05f;
    c->gp_hacc_k = 0.0f;
    c->sig_baro_ground = 0.17f;
    c->baro_var_pa2[0] = 61.7f; c->baro_var_pa2[1] = -20.5f; c->baro_var_pa2[2] = 3.36f;
    c->baro_m_per_pa = 0.084f;
    c->sig_tof = 0.0f;
    c->tof_sig_min = 0.01f;
    c->tof_sig_rel = 0.03f;
    c->tof_sig_k = 2.0f;
    c->tof_max_tilt_cos = 0.9396926f;
    c->tof_min_m = 0.05f;
    c->tof_max_m = 3.0f;
    c->sig_mag_yaw = 2.0f * DEG2RAD;
    c->sig_zupt = 0.05f;
    c->sig_zupt_gnd = 0.10f;
    c->tof_gnd_max = 0.30f;
    c->zaru_window = 1.0f;
    c->sig_grav = 0.15f;
    c->k_grav = 2.0f;
    c->noaid_s = 2.0f;

    for (uint32_t k = 0; k < INS_N_KIND; k++)
        c->gate[k] = 5.0f;

    c->p0_p = 0.1f;
    c->p0_v = 0.1f;
    c->p0_rp = 0.5f * DEG2RAD;
    c->p0_yaw_mag = 5.0f * DEG2RAD;
    c->p0_yaw_nomag = 180.0f * DEG2RAD;
    c->p0_bg = 1e-4f;
    c->p0_ba = 0.1f;
    c->p0_ba_xy = 0.02f;
    c->p0_bbaro = 1.0f;
    c->p_floor = 1e-12f;
}

void InsCfg_P0Diag(const InsCfg_t *c, uint8_t has_mag, float out[INS_N])
{
    const float yaw = has_mag ? c->p0_yaw_mag : c->p0_yaw_nomag;
    for (int i = 0; i < 3; i++)
    {
        out[INS_IP + i] = c->p0_p * c->p0_p;
        out[INS_IV + i] = c->p0_v * c->p0_v;
        out[INS_IBG + i] = c->p0_bg * c->p0_bg;
        out[INS_IBGPS + i] = c->gm_sig_gps[i] * c->gm_sig_gps[i];
    }
    out[INS_IBA + 0] = c->p0_ba_xy * c->p0_ba_xy;
    out[INS_IBA + 1] = c->p0_ba_xy * c->p0_ba_xy;
    out[INS_IBA + 2] = c->p0_ba * c->p0_ba;
    out[INS_IA + 0] = c->p0_rp * c->p0_rp;
    out[INS_IA + 1] = c->p0_rp * c->p0_rp;
    out[INS_IA + 2] = yaw * yaw;
    out[INS_IBBARO] = c->p0_bbaro * c->p0_bbaro;
}

float InsCfg_RBaro(const InsCfg_t *c, uint8_t has_duty, float duty)
{
    if (!has_duty)
        return c->sig_baro_ground * c->sig_baro_ground;
    float v = c->baro_var_pa2[0] * duty * duty + c->baro_var_pa2[1] * duty + c->baro_var_pa2[2];
    if (v < 0.5f)
        v = 0.5f;
    return v * c->baro_m_per_pa * c->baro_m_per_pa;
}

/* ============================================================
 *                          INIT
 * ============================================================ */
static void mask_P(InsEkf_t *e)
{
    for (int i = 0; i < INS_N; i++)
    {
        if (e->active[i])
            continue;
        for (int j = 0; j < INS_N; j++)
        {
            e->P[i][j] = 0.0f;
            e->P[j][i] = 0.0f;
        }
    }
}

void InsEkf_Init(InsEkf_t *e, const InsCfg_t *cfg, const InsNom_t *x0, const float p0_diag[INS_N])
{
    memset(e, 0, sizeof(*e));
    e->cfg = cfg;
    e->x = *x0;
    for (int i = 0; i < INS_N; i++)
    {
        e->active[i] = 1U;
        e->P[i][i] = p0_diag[i];
    }
    if (!cfg->use_bgps)
        e->active[INS_IBGPS] = e->active[INS_IBGPS + 1] = e->active[INS_IBGPS + 2] = 0U;
    if (!cfg->use_bbaro)
        e->active[INS_IBBARO] = 0U;
    for (int i = 0; i < 3; i++)
    {
        e->qc[0 + i] = cfg->vrw_a[i] * cfg->vrw_a[i];
        e->qc[3 + i] = cfg->arw_g[i] * cfg->arw_g[i];
        e->qc[6 + i] = cfg->rw_bg[i] * cfg->rw_bg[i];
        e->qc[9 + i] = cfg->rw_ba[i] * cfg->rw_ba[i];
        e->qc[12 + i] = 2.0f * cfg->gm_sig_gps[i] * cfg->gm_sig_gps[i] / cfg->gm_tau_gps[i];
    }
    e->qc[15] = cfg->rw_bbaro * cfg->rw_bbaro;
    e->noaid = 1U;
    e->g_ref = cfg->g;
    e->fly = 0U;
    e->gnd = 0U;
    mask_P(e);
}

/* ============================================================
 *                         PREDICT
 * ============================================================ */
void InsEkf_PropagateNominal(const InsCfg_t *cfg, InsNom_t *x, const float w_m[3], const float f_m[3], float dt)
{
    float R[3][3], fb[3], a[3], phi[3], dq[4];
    ins_qrot(x->q, R);
    for (int i = 0; i < 3; i++)
        fb[i] = f_m[i] - x->ba[i];
    ins_mat_vec(R, fb, a);
    a[2] += cfg->g;
    for (int i = 0; i < 3; i++)
    {
        x->p[i] = x->p[i] + x->v[i] * dt + 0.5f * a[i] * dt * dt;
        x->v[i] = x->v[i] + a[i] * dt;
        phi[i] = (w_m[i] - x->bg[i]) * dt;
        x->bgps[i] = x->bgps[i] * ins_exp_neg(dt / cfg->gm_tau_gps[i]);
    }
    ins_qexp(phi, dq);
    ins_qmul(x->q, dq, x->q);
    ins_qnormalize(x->q);
}

void InsEkf_SetFly(InsEkf_t *e, uint8_t fly)
{
    if (e->fly == fly)
        return;
    const float *v = fly ? e->cfg->vrw_a_fly : e->cfg->vrw_a;
    for (int i = 0; i < 3; i++)
        e->qc[i] = v[i] * v[i];
    e->fly = fly;
}

void InsEkf_Predict(InsEkf_t *e, const float w_m[3], const float f_m[3], float dt)
{
    const InsCfg_t *cfg = e->cfg;
    float (*P)[INS_N] = e->P;
    float R[3][3], S[3][3], Mva[3][3], Mvb[3][3], Maa[3][3], fb[3], w[3], eg[3];

    ins_qrot(e->x.q, R);
    for (int i = 0; i < 3; i++)
    {
        fb[i] = f_m[i] - e->x.ba[i];
        w[i] = w_m[i] - e->x.bg[i];
        eg[i] = ins_exp_neg(dt / cfg->gm_tau_gps[i]);
    }
    ins_skew(fb, S);
    ins_mat_mul(R, S, Mva);
    ins_skew(w, S);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
        {
            Mva[i][j] *= -dt;
            Mvb[i][j] = -R[i][j] * dt;
            Maa[i][j] = -S[i][j] * dt;
        }

    InsEkf_PropagateNominal(cfg, &e->x, w_m, f_m, dt);

    for (int j = 0; j < INS_N; j++)
    {
        float av[3], aa[3], aba[3], abg[3];
        for (int k = 0; k < 3; k++)
        {
            av[k] = P[INS_IV + k][j];
            aa[k] = P[INS_IA + k][j];
            aba[k] = P[INS_IBA + k][j];
            abg[k] = P[INS_IBG + k][j];
        }
        for (int i = 0; i < 3; i++)
        {
            P[INS_IP + i][j] += dt * av[i];
            P[INS_IV + i][j] = av[i] + Mva[i][0] * aa[0] + Mva[i][1] * aa[1] + Mva[i][2] * aa[2]
                                     + Mvb[i][0] * aba[0] + Mvb[i][1] * aba[1] + Mvb[i][2] * aba[2];
            P[INS_IA + i][j] = aa[i] + Maa[i][0] * aa[0] + Maa[i][1] * aa[1] + Maa[i][2] * aa[2] - dt * abg[i];
            P[INS_IBGPS + i][j] *= eg[i];
        }
    }
    for (int r = 0; r < INS_N; r++)
    {
        float *row = P[r];
        float av[3], aa[3], aba[3], abg[3];
        for (int k = 0; k < 3; k++)
        {
            av[k] = row[INS_IV + k];
            aa[k] = row[INS_IA + k];
            aba[k] = row[INS_IBA + k];
            abg[k] = row[INS_IBG + k];
        }
        for (int i = 0; i < 3; i++)
        {
            row[INS_IP + i] += dt * av[i];
            row[INS_IV + i] = av[i] + Mva[i][0] * aa[0] + Mva[i][1] * aa[1] + Mva[i][2] * aa[2]
                                    + Mvb[i][0] * aba[0] + Mvb[i][1] * aba[1] + Mvb[i][2] * aba[2];
            row[INS_IA + i] = aa[i] + Maa[i][0] * aa[0] + Maa[i][1] * aa[1] + Maa[i][2] * aa[2] - dt * abg[i];
            row[INS_IBGPS + i] *= eg[i];
        }
    }

    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            const float q = (R[i][0] * e->qc[0] * R[j][0] + R[i][1] * e->qc[1] * R[j][1]
                             + R[i][2] * e->qc[2] * R[j][2]) * dt;
            P[INS_IV + i][INS_IV + j] += q;
        }
        P[INS_IA + i][INS_IA + i] += e->qc[3 + i] * dt;
        P[INS_IBG + i][INS_IBG + i] += e->qc[6 + i] * dt;
        P[INS_IBA + i][INS_IBA + i] += e->qc[9 + i] * dt;
        P[INS_IBGPS + i][INS_IBGPS + i] += cfg->gm_sig_gps[i] * cfg->gm_sig_gps[i] * (1.0f - eg[i] * eg[i]);
    }
    P[INS_IBBARO][INS_IBBARO] += e->qc[15] * dt;

    for (int i = 0; i < INS_N; i++)
        for (int j = i + 1; j < INS_N; j++)
        {
            const float m = 0.5f * (P[i][j] + P[j][i]);
            P[i][j] = m;
            P[j][i] = m;
        }
    mask_P(e);
    for (int i = 0; i < 3; i++)
        e->omega_m[i] = w_m[i];
}

void InsEkf_AddGapNoise(InsEkf_t *e, float dt)
{
    const float qa = (INS_GAP_ACC_SIG * dt) * (INS_GAP_ACC_SIG * dt);
    const float qg = (INS_GAP_GYR_SIG * dt) * (INS_GAP_GYR_SIG * dt);
    for (int i = 0; i < 3; i++)
    {
        e->P[INS_IV + i][INS_IV + i] += qa;
        e->P[INS_IA + i][INS_IA + i] += qg;
    }
}

/* ============================================================
 *                     MEASUREMENT MODELS
 * ============================================================ */
static float tof_sigma(const InsCfg_t *c, float r, float sd)
{
    if (c->sig_tof > 0.0f)
        return c->sig_tof;
    const float s = (sd > 0.0f) ? c->tof_sig_k * sd : c->tof_sig_rel * r;
    return (s > c->tof_sig_min) ? s : c->tof_sig_min;
}

static float gv_var(const InsCfg_t *c, int i, float s_acc)
{
    const float d = s_acc - c->gv_sacc0;
    const float a = (d > 0.0f) ? c->gv_sacc_k * d : 0.0f;
    return c->sig_gv[i] * c->sig_gv[i] + a * a;
}

static float gp_var_extra(const InsCfg_t *c, float h_acc)
{
    const float a = c->gp_hacc_k * h_acc;
    return a * a;
}

uint8_t InsEkf_Eval(const InsEkf_t *e, uint8_t kind, const float *z, float y[3], float H[3][INS_N], float r[3])
{
    const InsCfg_t *c = e->cfg;
    const InsNom_t *x = &e->x;
    float R[3][3], S[3][3], M[3][3], t[3], u[3];
    memset(H, 0, sizeof(float) * 3U * INS_N);
    ins_qrot(x->q, R);

    switch (kind)
    {
    case INS_GV:
    {
        float w[3];
        for (int i = 0; i < 3; i++)
            w[i] = e->omega_m[i] - x->bg[i];
        ins_cross(w, c->r_b, t);
        ins_mat_vec(R, t, u);
        ins_skew(t, S);
        ins_mat_mul(R, S, M);
        ins_skew(c->r_b, S);
        float N[3][3];
        ins_mat_mul(R, S, N);
        for (int i = 0; i < 3; i++)
        {
            y[i] = z[i] - (x->v[i] + u[i]);
            H[i][INS_IV + i] = 1.0f;
            for (int j = 0; j < 3; j++)
            {
                H[i][INS_IA + j] = -M[i][j];
                H[i][INS_IBG + j] = N[i][j];
            }
            r[i] = gv_var(c, i, z[3]);
        }
        return 3U;
    }
    case INS_GP:
    {
        ins_mat_vec(R, c->r_b, u);
        ins_skew(c->r_b, S);
        ins_mat_mul(R, S, M);
        for (int i = 0; i < 3; i++)
        {
            y[i] = z[i] - (x->p[i] + u[i] + x->bgps[i]);
            H[i][INS_IP + i] = 1.0f;
            H[i][INS_IBGPS + i] = 1.0f;
            for (int j = 0; j < 3; j++)
                H[i][INS_IA + j] = -M[i][j];
            const float s = c->use_bgps ? c->sig_gp_bgps[i] : c->gm_sig_gps[i];
            r[i] = s * s + gp_var_extra(c, z[3]);
        }
        return 3U;
    }
    case INS_BARO:
        y[0] = z[0] - (-x->p[2] + x->bbaro);
        H[0][INS_IP + 2] = -1.0f;
        H[0][INS_IBBARO] = 1.0f;
        r[0] = InsCfg_RBaro(c, e->has_duty, e->duty);
        return 1U;
    case INS_TOF:
    {
        if (!e->has_gnd)
            return 0U;
        const float rng = z[0];
        if (!(rng >= c->tof_min_m && rng <= c->tof_max_m))
            return 0U;
        const float D = R[2][2];
        if (D < c->tof_max_tilt_cos)
            return 0U;
        const float cv[3] = { R[2][0], R[2][1], R[2][2] };
        const float N = e->p_d_gnd - x->p[2] - (cv[0] * c->r_t[0] + cv[1] * c->r_t[1] + cv[2] * c->r_t[2]);
        const float dD[3] = { -R[2][1], R[2][0], 0.0f };
        float dN[3];
        ins_cross(cv, c->r_t, dN);
        y[0] = rng - N / D;
        H[0][INS_IP + 2] = -1.0f / D;
        for (int j = 0; j < 3; j++)
            H[0][INS_IA + j] = (dN[j] * D - N * dD[j]) / (D * D);
        const float s = tof_sigma(c, rng, z[1]);
        r[0] = s * s;
        return 1U;
    }
    case INS_MAG:
    {
        float roll, pitch, yaw;
        ins_q_to_euler(x->q, &roll, &pitch, &yaw);
        const float zy = ins_mag_yaw(z, roll, pitch, c->mag_decl);
        y[0] = ins_wrap_pi(zy - yaw);
        const float cp = cosf(pitch);
        H[0][INS_IA + 1] = sinf(roll) / cp;
        H[0][INS_IA + 2] = cosf(roll) / cp;
        r[0] = c->sig_mag_yaw * c->sig_mag_yaw;
        return 1U;
    }
    case INS_ZUPT:
    {
        const float s = (z[0] > 0.0f) ? z[0] : c->sig_zupt;
        for (int i = 0; i < 3; i++)
        {
            y[i] = -x->v[i];
            H[i][INS_IV + i] = 1.0f;
            r[i] = s * s;
        }
        return 3U;
    }
    case INS_ZARU:
        for (int i = 0; i < 3; i++)
        {
            y[i] = z[i] - x->bg[i];
            H[i][INS_IBG + i] = 1.0f;
            r[i] = c->arw_g[i] * c->arw_g[i] / c->zaru_window;
        }
        return 3U;
    case INS_GRAV:
    {
        if (!e->noaid)
            return 0U;
        const float g = e->g_ref;
        u[0] = R[2][0]; u[1] = R[2][1]; u[2] = R[2][2];
        const float zn = sqrtf(z[0] * z[0] + z[1] * z[1] + z[2] * z[2]);
        const float s = c->sig_grav + c->k_grav * fabsf(zn - g);
        ins_skew(u, S);
        for (int i = 0; i < 2; i++)
        {
            y[i] = z[i] - (-g * u[i] + x->ba[i]);
            for (int j = 0; j < 3; j++)
                H[i][INS_IA + j] = -g * S[i][j];
            H[i][INS_IBA + i] = 1.0f;
            r[i] = s * s;
        }
        return 2U;
    }
    default:
        return 0U;
    }
}

/* ============================================================
 *                         UPDATE
 * ============================================================ */
static void inject(InsNom_t *x, const float dx[INS_N])
{
    float dq[4];
    for (int i = 0; i < 3; i++)
    {
        x->p[i] += dx[INS_IP + i];
        x->v[i] += dx[INS_IV + i];
        x->bg[i] += dx[INS_IBG + i];
        x->ba[i] += dx[INS_IBA + i];
        x->bgps[i] += dx[INS_IBGPS + i];
    }
    x->bbaro += dx[INS_IBBARO];
    ins_qexp(&dx[INS_IA], dq);
    ins_qmul(x->q, dq, x->q);
    ins_qnormalize(x->q);
}

static float h_p_ht(const float (*P)[INS_N], const float H[INS_N])
{
    float s = 0.0f;
    for (int i = 0; i < INS_N; i++)
    {
        if (H[i] == 0.0f)
            continue;
        float a = 0.0f;
        for (int j = 0; j < INS_N; j++)
            a += P[i][j] * H[j];
        s += H[i] * a;
    }
    return s;
}

static uint8_t k_allowed(uint8_t kind, int i)
{
    if (kind == INS_TOF)
        return (uint8_t)(i < INS_IA || i == INS_IBA + 2 || i == INS_IBBARO);
    return 1U;
}

static void update_scalar(InsEkf_t *e, uint8_t kind, float y, const float H[INS_N], float r)
{
    float (*P)[INS_N] = e->P;
    float hp[INS_N], K[INS_N], dx[INS_N];
    float S = r;
    for (int i = 0; i < INS_N; i++)
    {
        float a = 0.0f;
        for (int j = 0; j < INS_N; j++)
            a += P[i][j] * H[j];
        hp[i] = a;
    }
    for (int i = 0; i < INS_N; i++)
        S += H[i] * hp[i];
    const float inv = 1.0f / S;
    for (int i = 0; i < INS_N; i++)
        K[i] = (e->active[i] && k_allowed(kind, i)) ? hp[i] * inv : 0.0f;
    for (int i = 0; i < INS_N; i++)
        for (int j = 0; j < INS_N; j++)
            P[i][j] = P[i][j] - K[i] * hp[j] - hp[i] * K[j] + S * K[i] * K[j];
    for (int i = 0; i < INS_N; i++)
        for (int j = i + 1; j < INS_N; j++)
        {
            const float m = 0.5f * (P[i][j] + P[j][i]);
            P[i][j] = m;
            P[j][i] = m;
        }
    for (int i = 0; i < INS_N; i++)
        if (e->active[i] && P[i][i] < e->cfg->p_floor)
            P[i][i] = e->cfg->p_floor;
    for (int i = 0; i < INS_N; i++)
        dx[i] = K[i] * y;
    inject(&e->x, dx);
}

static uint16_t reset_run_max(uint8_t kind)
{
    switch (kind)
    {
    case INS_GV:   return INS_RESET_RUN_GV;
    case INS_GP:   return INS_RESET_RUN_GP;
    case INS_BARO: return INS_RESET_RUN_BARO;
    case INS_TOF:  return INS_RESET_RUN_TOF;
    case INS_MAG:  return INS_RESET_RUN_MAG;
    case INS_ZUPT: return INS_RESET_RUN_ZUPT;
    case INS_GRAV: return INS_RESET_RUN_GRAV;
    default:       return 0U;
    }
}

/* ============================================================
 *                      MAG FIELD CHECK
 * ============================================================ */
float InsEkf_MagMotor(float duty, float vbat)
{
    const float u = duty * vbat / INS_MAG_MOT_V;
    return (u > 0.0f) ? powf(u, INS_MAG_MOT_N) : 0.0f;
}

uint8_t InsEkf_MagFieldOk(const InsEkf_t *e, const float z[4])
{
    const float m[3] = { z[0] - INS_MAG_MOT_X * z[3],
                         z[1] - INS_MAG_MOT_Y * z[3],
                         z[2] - INS_MAG_MOT_Z * z[3] };
    float R[3][3], b[3];
    ins_qrot(e->x.q, R);
    ins_mat_vec(R, m, b);
    const float n = sqrtf(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]);
    if (!(n >= INS_MAG_NORM_MIN && n <= INS_MAG_NORM_MAX))
        return 0U;
    const float inc = atan2f(b[2], sqrtf(b[0] * b[0] + b[1] * b[1]));
    return (uint8_t)(fabsf(inc - INS_MAG_INC_REF) <= INS_MAG_INC_DEV);
}

uint8_t InsEkf_Fuse(InsEkf_t *e, uint8_t kind, const float *z, InsUpd_t out[3])
{
    float y[3], H[3][INS_N], r[3];
    const uint8_t m = InsEkf_Eval(e, kind, z, y, H, r);
    if (m == 0U)
        return 0U;
    const float g = e->cfg->gate[kind];
    uint8_t bad = 0U;
    for (uint8_t i = 0; i < m; i++)
    {
        const float S = h_p_ht((const float (*)[INS_N])e->P, H[i]) + r[i];
        const float tr = y[i] * y[i] / (S * g * g);
        out[i].kind = kind;
        out[i].axis = i;
        out[i].accepted = 0U;
        out[i].reset = 0U;
        out[i].y = y[i];
        out[i].sqrtS = sqrtf(S);
        out[i].test_ratio = tr;
        if (!(tr <= 1.0f))
            bad = 1U;
    }
    if (bad)
    {
        if (kind == INS_MAG && !InsEkf_MagFieldOk(e, z))
        {
            e->reject_run[kind] = 0U;
            return m;
        }
        e->reject_run[kind]++;
        const uint16_t mx = reset_run_max(kind);
        if (mx != 0U && e->reject_run[kind] >= mx)
        {
            InsEkf_ResetFor(e, kind, z);
            e->reject_run[kind] = 0U;
            for (uint8_t i = 0; i < m; i++)
                out[i].reset = 1U;
        }
        return m;
    }
    e->reject_run[kind] = 0U;
    for (uint8_t i = 0; i < m; i++)
    {
        if (i > 0U)
            (void)InsEkf_Eval(e, kind, z, y, H, r);
        update_scalar(e, kind, y[i], H[i], r[i]);
        out[i].accepted = 1U;
    }
    return m;
}

/* ============================================================
 *                          RESET
 * ============================================================ */
static void reset_block(InsEkf_t *e, int s, int n, const float *var)
{
    for (int i = s; i < s + n; i++)
        for (int j = 0; j < INS_N; j++)
        {
            e->P[i][j] = 0.0f;
            e->P[j][i] = 0.0f;
        }
    for (int i = 0; i < n; i++)
        e->P[s + i][s + i] = var[i];
    mask_P(e);
}

void InsEkf_ResetFor(InsEkf_t *e, uint8_t kind, const float *z)
{
    const InsCfg_t *c = e->cfg;
    InsNom_t *x = &e->x;
    float R[3][3], t[3], u[3], var[3];
    ins_qrot(x->q, R);
    switch (kind)
    {
    case INS_GV:
    {
        float w[3];
        for (int i = 0; i < 3; i++)
            w[i] = e->omega_m[i] - x->bg[i];
        ins_cross(w, c->r_b, t);
        ins_mat_vec(R, t, u);
        for (int i = 0; i < 3; i++)
        {
            x->v[i] = z[i] - u[i];
            var[i] = 4.0f * gv_var(c, i, z[3]);
        }
        reset_block(e, INS_IV, 3, var);
        break;
    }
    case INS_GP:
        ins_mat_vec(R, c->r_b, u);
        for (int i = 0; i < 3; i++)
        {
            x->p[i] = z[i] - u[i] - x->bgps[i];
            var[i] = c->sig_gp_bgps[i] * c->sig_gp_bgps[i]
                   + (c->use_bgps ? 0.0f : c->gm_sig_gps[i] * c->gm_sig_gps[i]) + gp_var_extra(c, z[3]);
        }
        reset_block(e, INS_IP, 3, var);
        break;
    case INS_BARO:
        if (e->active[INS_IBBARO])
        {
            x->bbaro = z[0] + x->p[2];
            var[0] = InsCfg_RBaro(c, e->has_duty, e->duty);
            reset_block(e, INS_IBBARO, 1, var);
        }
        break;
    case INS_TOF:
        if (e->gnd && e->has_gnd)
        {
            x->p[2] = e->p_d_gnd - (R[2][0] * c->r_t[0] + R[2][1] * c->r_t[1] + R[2][2] * c->r_t[2]) - z[0] * R[2][2];
            const float s = tof_sigma(c, z[0], z[1]);
            var[0] = s * s;
            reset_block(e, INS_IP + 2, 1, var);
            break;
        }
        e->p_d_gnd = x->p[2] + R[2][0] * c->r_t[0] + R[2][1] * c->r_t[1] + R[2][2] * c->r_t[2] + z[0] * R[2][2];
        e->has_gnd = 1U;
        break;
    case INS_MAG:
    {
        float roll, pitch, yaw;
        ins_q_to_euler(x->q, &roll, &pitch, &yaw);
        const float zy = ins_mag_yaw(z, roll, pitch, c->mag_decl);
        ins_euler_to_q(roll, pitch, ins_wrap_pi(zy), x->q);
        for (int j = 0; j < INS_N; j++)
        {
            e->P[INS_IA + 2][j] = 0.0f;
            e->P[j][INS_IA + 2] = 0.0f;
        }
        e->P[INS_IA + 2][INS_IA + 2] = c->sig_mag_yaw * c->sig_mag_yaw;
        break;
    }
    case INS_ZUPT:
    {
        const float s = (z[0] > 0.0f) ? z[0] : c->sig_zupt;
        for (int i = 0; i < 3; i++)
        {
            x->v[i] = 0.0f;
            var[i] = (2.0f * s) * (2.0f * s);
        }
        reset_block(e, INS_IV, 3, var);
        break;
    }
    case INS_GRAV:
    {
        float fb[3], roll, pitch, yaw;
        for (int i = 0; i < 3; i++)
            fb[i] = z[i] - x->ba[i];
        const float nf = sqrtf(fb[0] * fb[0] + fb[1] * fb[1] + fb[2] * fb[2]);
        float sp = fb[0] / nf;
        if (sp > 1.0f) sp = 1.0f;
        if (sp < -1.0f) sp = -1.0f;
        ins_q_to_euler(x->q, &roll, &pitch, &yaw);
        roll = atan2f(-fb[1], -fb[2]);
        pitch = asinf(sp);
        ins_euler_to_q(roll, pitch, yaw, x->q);
        for (int k = 0; k < 2; k++)
            for (int j = 0; j < INS_N; j++)
            {
                e->P[INS_IA + k][j] = 0.0f;
                e->P[j][INS_IA + k] = 0.0f;
            }
        const float sa = 2.0f * c->sig_grav / e->g_ref;
        e->P[INS_IA][INS_IA] = sa * sa;
        e->P[INS_IA + 1][INS_IA + 1] = sa * sa;
        break;
    }
    default:
        break;
    }
    e->n_reset++;
}

void InsEkf_Sigma(const InsEkf_t *e, float out[INS_N])
{
    for (int i = 0; i < INS_N; i++)
        out[i] = (e->P[i][i] > 0.0f) ? sqrtf(e->P[i][i]) : 0.0f;
}
