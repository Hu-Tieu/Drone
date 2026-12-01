/* ============================================================
 *        attitude_ekf.c - EKF tu the (error-state, quaternion)
 * ============================================================ */
#include "1_Estimation/attitude_ekf.h"
#include "Config/filter_params.h"
#include "Config/vehicle_params.h"
#include "Lib/math_utils.h"
#include "6_Runtime/scheduler.h"
#include <math.h>
#include <string.h>

#define DEG2RAD ((float)M_PI / 180.0f)

/* ============================================================
 *                       QUATERNION
 * ============================================================ */
static void q_mul(const float a[4], const float b[4], float out[4])
{
    const float w = a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3];
    const float x = a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2];
    const float y = a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1];
    const float z = a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0];
    out[0] = w; out[1] = x; out[2] = y; out[3] = z;
}

static void q_exp(float vx, float vy, float vz, float out[4])
{
    const float a2 = vx*vx + vy*vy + vz*vz;
    const float s = 0.5f * (1.0f - a2 / 24.0f);
    out[0] = 1.0f - a2 / 8.0f;
    out[1] = vx * s;
    out[2] = vy * s;
    out[3] = vz * s;
}

static void q_normalize(float q[4])
{
    const float n = sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
    if (n > 1.0e-6f)
    {
        const float k = 1.0f / n;
        q[0] *= k; q[1] *= k; q[2] *= k; q[3] *= k;
    }
    else
    {
        q[0] = 1.0f; q[1] = 0.0f; q[2] = 0.0f; q[3] = 0.0f;
    }
}

static void q_dcm(const float q[4], float C[9])
{
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    C[0] = 1.0f - 2.0f*(y*y + z*z); C[1] = 2.0f*(x*y - w*z);        C[2] = 2.0f*(x*z + w*y);
    C[3] = 2.0f*(x*y + w*z);        C[4] = 1.0f - 2.0f*(x*x + z*z); C[5] = 2.0f*(y*z - w*x);
    C[6] = 2.0f*(x*z - w*y);        C[7] = 2.0f*(y*z + w*x);        C[8] = 1.0f - 2.0f*(x*x + y*y);
}

static void q_euler(const float q[4], float e[3])
{
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    e[0] = atan2f(2.0f*(w*x + y*z), 1.0f - 2.0f*(x*x + y*y));
    e[1] = asinf(clampf(2.0f*(w*y - z*x), -1.0f, 1.0f));
    e[2] = atan2f(2.0f*(w*z + x*y), 1.0f - 2.0f*(y*y + z*z));
}

static void q_from_euler(float r, float p, float y, float q[4])
{
    const float qr[4] = {cosf(0.5f*r), sinf(0.5f*r), 0.0f, 0.0f};
    const float qp[4] = {cosf(0.5f*p), 0.0f, sinf(0.5f*p), 0.0f};
    const float qy[4] = {cosf(0.5f*y), 0.0f, 0.0f, sinf(0.5f*y)};
    float t[4];
    q_mul(qp, qr, t);
    q_mul(qy, t, q);
    q_normalize(q);
}

/* ============================================================
 *                     COVARIANCE HELPERS
 * ============================================================ */
static void p_init(AttEkf_t *e)
{
    const float a = ATT_EKF_P0_ANGLE_DEG * DEG2RAD;
    const float y = ATT_EKF_P0_YAW_DEG * DEG2RAD;
    const float b = ATT_EKF_P0_BIAS_DPS * DEG2RAD;
    memset(e->P, 0, sizeof(e->P));
    e->P[0]  = a * a;
    e->P[7]  = a * a;
    e->P[14] = y * y;
    e->P[21] = b * b;
    e->P[28] = b * b;
    e->P[35] = b * b;
}

static void p_condition(float P[36])
{
    for (int i = 0; i < 6; i++)
    {
        for (int j = i + 1; j < 6; j++)
        {
            const float m = 0.5f * (P[i*6 + j] + P[j*6 + i]);
            P[i*6 + j] = m;
            P[j*6 + i] = m;
        }
        if (P[i*6 + i] < ATT_EKF_P_FLOOR)
            P[i*6 + i] = ATT_EKF_P_FLOOR;
    }
}

static void inject(AttEkf_t *e, const float dx[6])
{
    float dq[4], t[4];
    q_exp(dx[0], dx[1], dx[2], dq);
    q_mul(dq, e->q, t);
    memcpy(e->q, t, sizeof(t));
    q_normalize(e->q);
    for (int i = 0; i < 3; i++)
        e->bg[i] = clampf(e->bg[i] + dx[3 + i], -ATT_EKF_BIAS_MAX_RAD_S, ATT_EKF_BIAS_MAX_RAD_S);
    q_euler(e->q, e->euler);
}

static float scalar_update(float P[36], float dx[6], const float h[6], float nu0, float R,
                           uint8_t learn_bias, const float *g_body)
{
    float ph[6];
    float k[6];
    float hdx = 0.0f;
    for (int i = 0; i < 6; i++)
    {
        float s = 0.0f;
        for (int j = 0; j < 6; j++)
            s += P[i*6 + j] * h[j];
        ph[i] = s;
        hdx += h[i] * dx[i];
    }
    float S = R;
    for (int i = 0; i < 6; i++)
        S += h[i] * ph[i];
    const float nu = nu0 - hdx;
    const float inv = 1.0f / S;
    for (int i = 0; i < 6; i++)
        k[i] = ((i >= 3) && (learn_bias == 0U)) ? 0.0f : ph[i] * inv;
    if ((learn_bias != 0U) && (g_body != NULL))
    {
        const float kg = k[3]*g_body[0] + k[4]*g_body[1] + k[5]*g_body[2];
        for (int i = 0; i < 3; i++)
            k[3 + i] -= kg * g_body[i];
    }
    for (int i = 0; i < 6; i++)
    {
        dx[i] += k[i] * nu;
        for (int j = 0; j < 6; j++)
            P[i*6 + j] += -k[i] * ph[j] - ph[i] * k[j] + k[i] * S * k[j];
    }
    return nu * nu * inv;
}

static void reinit_block(float P[36], int i0, int n, float var)
{
    for (int i = i0; i < i0 + n; i++)
    {
        for (int j = 0; j < 6; j++)
        {
            P[i*6 + j] = 0.0f;
            P[j*6 + i] = 0.0f;
        }
        P[i*6 + i] = var;
    }
}

/* ============================================================
 *                          RESET
 * ============================================================ */
void AttEkf_Reset(AttEkf_t *e)
{
    if (e == NULL)
        return;
    memset(e, 0, sizeof(*e));
    e->q[0] = 1.0f;
    p_init(e);
}

void AttEkf_ResetBias(AttEkf_t *e)
{
    if (e == NULL)
        return;
    const float b = ATT_EKF_P0_BIAS_DPS * DEG2RAD;
    for (int i = 0; i < 3; i++)
    {
        e->bg[i] = 0.0f;
        for (int j = 0; j < 6; j++)
        {
            e->P[(3 + i)*6 + j] = 0.0f;
            e->P[j*6 + 3 + i] = 0.0f;
        }
        e->P[(3 + i)*6 + 3 + i] = b * b;
    }
}

/* ============================================================
 *                    PREDICT (GYRO 800Hz)
 * ============================================================ */
void AttEkf_Predict(AttEkf_t *e, const DroneState_t *state)
{
    if ((e == NULL) || (e->initialized == 0U))
        return;

    const float dt = dt_or_nominal(state->dt_gyro, 1.0f / (float)GYRO_UPDATE_HZ);
    const float wx = state->omega_body.x - e->bg[0];
    const float wy = state->omega_body.y - e->bg[1];
    const float wz = state->omega_body.z - e->bg[2];

    float dq[4], t[4];
    q_exp(wx * dt, wy * dt, wz * dt, dq);
    q_mul(e->q, dq, t);
    memcpy(e->q, t, sizeof(t));
    q_normalize(e->q);

    float C[9];
    q_dcm(e->q, C);
    float A[9];
    for (int i = 0; i < 9; i++)
        A[i] = -C[i] * dt;

    float *P = e->P;
    float P11[9], P12[9], P22[9];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
        {
            P11[i*3 + j] = P[i*6 + j];
            P12[i*3 + j] = P[i*6 + 3 + j];
            P22[i*3 + j] = P[(3 + i)*6 + 3 + j];
        }

    float AP22[9], AP12T[9];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
        {
            float s1 = 0.0f, s2 = 0.0f;
            for (int k = 0; k < 3; k++)
            {
                s1 += A[i*3 + k] * P22[k*3 + j];
                s2 += A[i*3 + k] * P12[j*3 + k];
            }
            AP22[i*3 + j] = s1;
            AP12T[i*3 + j] = s2;
        }

    const float ng = (e->in_flight ? ATT_EKF_NG_FLIGHT_DPS : ATT_EKF_NG_GROUND_DPS) * DEG2RAD;
    const float sb = ATT_EKF_SBG_DPS_RTS * DEG2RAD;
    const float sf = ATT_EKF_GYRO_SF_RTS * sqrtf(state->omega_body.x * state->omega_body.x +
                                                 state->omega_body.y * state->omega_body.y +
                                                 state->omega_body.z * state->omega_body.z);
    const float qa = ng * ng * dt;
    const float qt = sf * sf * dt;
    const float qb = sb * sb * dt;

    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
        {
            float aPa = 0.0f;
            for (int k = 0; k < 3; k++)
                aPa += AP22[i*3 + k] * A[j*3 + k];
            float n11 = P11[i*3 + j] + AP12T[i*3 + j] + AP12T[j*3 + i] + aPa;
            if (i == j)
                n11 += qa + ((i < 2) ? qt : 0.0f);
            P[i*6 + j] = n11;
            const float n12 = P12[i*3 + j] + AP22[i*3 + j];
            P[i*6 + 3 + j] = n12;
            P[(3 + j)*6 + i] = n12;
            if (i == j)
                P[(3 + i)*6 + 3 + j] = P22[i*3 + j] + qb;
        }
    p_condition(P);
    q_euler(e->q, e->euler);
}

/* ============================================================
 *                  UPDATE ACCEL (200Hz)
 * ============================================================ */
static inline float ekf_soft_weight(float x, float sigma)
{
    const float r = x / sigma;
    return expf(-r * r);
}

void AttEkf_UpdateAccel(AttEkf_t *e, const DroneState_t *state)
{
    if (e == NULL)
        return;

    const FilterTuning_t *ft = FilterParams_Get();
    float ax = state->accel_body.x;
    float ay = state->accel_body.y;
    float az = state->accel_body.z;
    const float thrust = state->total_thrust;
    if ((ft->thrust_az_comp != 0U) && ((thrust - DRONE_MASS * GRAVITY) / DRONE_MASS > 0.0f))
        az -= (thrust - DRONE_MASS * GRAVITY) / DRONE_MASS;

    e->in_flight = (uint8_t)(thrust > ft->flight_thrust_ratio * DRONE_MASS * GRAVITY);
    const float n = sqrtf(ax*ax + ay*ay + az*az);
    if (n < 1.0f)
        return;

    if (e->initialized == 0U)
    {
        const float r = atan2f(ay, az);
        const float p = atan2f(-ax, sqrtf(ay*ay + az*az));
        q_from_euler(r, p, state->euler.z, e->q);
        p_init(e);
        e->initialized = 1U;
        q_euler(e->q, e->euler);
        e->flags = ATT_EKF_FLAG_INIT;
        return;
    }

    uint8_t flags = (uint8_t)(ATT_EKF_FLAG_INIT | (e->flags & (ATT_EKF_FLAG_MAG_USED | ATT_EKF_FLAG_MAG_GATED)));
    if (e->in_flight)
        flags |= ATT_EKF_FLAG_IN_FLIGHT;

    const float g_ref = (state->gravity_est > 0.1f) ? state->gravity_est : GRAVITY;
    const float p = state->omega_body.x, q = state->omega_body.y, r = state->omega_body.z;
    const float w = ekf_soft_weight(n - g_ref, ft->norm_sigma_m_s2) *
                    ekf_soft_weight(sqrtf(p*p + q*q + r*r), ft->rate_sigma_rad_s);
    e->acc_weight = w;

    const float rate = sqrtf(p*p + q*q + r*r);
    e->stationary = (uint8_t)((fabsf(n - g_ref) < ATT_EKF_STAT_NORM_M_S2) &&
                              (rate < ATT_EKF_STAT_RATE_DPS * DEG2RAD) && (e->in_flight == 0U));
    if (e->stationary)
    {
        flags |= ATT_EKF_FLAG_STATIONARY;
        if (e->stationary_ticks < 0xFFFFU)
            e->stationary_ticks++;
    }
    else
    {
        e->stationary_ticks = 0U;
    }
    const uint8_t learn = (uint8_t)(e->stationary_ticks >= ATT_EKF_STAT_LEARN_TICKS);

    if (e->in_flight && (ft->accel_in_flight == 0U))
    {
        e->flags = flags;
        return;
    }

    float C[9];
    q_dcm(e->q, C);
    const float u[3] = {ax / n, ay / n, az / n};

    const float dens = (e->in_flight ? ATT_EKF_ACC_FLIGHT_DEG : ATT_EKF_ACC_GROUND_DEG) * DEG2RAD;
    const float dt_acc = dt_or_nominal(state->dt_accel, 1.0f / (float)ACCEL_UPDATE_HZ);
    const float lag = rate * ATT_EKF_ACC_LAG_S;
    const float R = dens * dens / dt_acc / ((w > ATT_EKF_W_MIN) ? w : ATT_EKF_W_MIN) + lag * lag;

    float Pw[36];
    float dx[6] = {0};
    memcpy(Pw, e->P, sizeof(Pw));
    float nis = 0.0f;
    for (int i = 0; i < 3; i++)
    {
        const float h[6] = {C[3 + i], -C[i], 0.0f, 0.0f, 0.0f, 0.0f};
        const float nu0 = u[i] - C[6 + i];
        nis += scalar_update(Pw, dx, h, nu0, R, learn, u);
    }
    e->nis_acc = nis;

    if (nis > ATT_EKF_ACC_GATE)
    {
        e->acc_gate_run++;
        e->acc_gated++;
        flags |= ATT_EKF_FLAG_ACC_GATED;
        if ((e->acc_gate_run >= ATT_EKF_GATE_RUN_MAX) && e->stationary)
        {
            const float rr = atan2f(ay, az);
            const float pp = atan2f(-ax, sqrtf(ay*ay + az*az));
            q_from_euler(rr, pp, e->euler[2], e->q);
            q_euler(e->q, e->euler);
            const float va = ATT_EKF_REINIT_ANGLE_DEG * DEG2RAD;
            reinit_block(e->P, 0, 2, va * va);
            e->acc_gate_run = 0U;
            e->reinit_count++;
        }
        e->flags = flags;
        return;
    }

    memcpy(e->P, Pw, sizeof(Pw));
    p_condition(e->P);
    inject(e, dx);
    e->acc_gate_run = 0U;
    e->acc_updates++;
    e->flags = (uint8_t)(flags | ATT_EKF_FLAG_ACC_USED);
}

/* ============================================================
 *                   UPDATE MAG (25Hz)
 * ============================================================ */
void AttEkf_UpdateMag(AttEkf_t *e, const DroneState_t *state)
{
    if ((e == NULL) || (e->initialized == 0U))
        return;

    const float mx = state->mag.x, my = state->mag.y, mz = state->mag.z;
    if ((mx*mx + my*my + mz*mz) < 1.0f)
        return;

    const float phi = e->euler[0], theta = e->euler[1];
    const float sphi = sinf(phi), cphi = cosf(phi);
    const float sth = sinf(theta), cth = cosf(theta);
    const float mx_h = mx * cth + my * sphi * sth + mz * cphi * sth;
    const float my_h = my * cphi - mz * sphi;
    const float psi_mag = -atan2f(my_h, mx_h);

    const float nu0 = wrap_pi(psi_mag - e->euler[2]);
    const float sm = ATT_EKF_MAG_SIGMA_DEG * DEG2RAD;
    const float h[6] = {0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f};

    float Pw[36];
    float dx[6] = {0};
    memcpy(Pw, e->P, sizeof(Pw));
    const float nis = scalar_update(Pw, dx, h, nu0, sm * sm, 0U, NULL);
    e->nis_mag = nis;

    uint8_t flags = (uint8_t)(e->flags & (uint8_t)~(ATT_EKF_FLAG_MAG_USED | ATT_EKF_FLAG_MAG_GATED));
    if (nis > ATT_EKF_MAG_GATE)
    {
        e->mag_gate_run++;
        e->mag_gated++;
        if ((e->mag_gate_run >= ATT_EKF_GATE_RUN_MAG_MAX) && e->stationary)
        {
            q_from_euler(e->euler[0], e->euler[1], psi_mag, e->q);
            q_euler(e->q, e->euler);
            const float vy = ATT_EKF_REINIT_YAW_DEG * DEG2RAD;
            const float vb = ATT_EKF_REINIT_BIAS_DPS * DEG2RAD;
            reinit_block(e->P, 2, 1, vy * vy);
            reinit_block(e->P, 5, 1, vb * vb);
            e->mag_gate_run = 0U;
            e->reinit_count++;
        }
        e->flags = (uint8_t)(flags | ATT_EKF_FLAG_MAG_GATED);
        return;
    }

    memcpy(e->P, Pw, sizeof(Pw));
    p_condition(e->P);
    inject(e, dx);
    e->mag_gate_run = 0U;
    e->mag_updates++;
    e->flags = (uint8_t)(flags | ATT_EKF_FLAG_MAG_USED);
}
