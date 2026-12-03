#ifndef APP_1_ESTIMATION_INS_QUAT_H_
#define APP_1_ESTIMATION_INS_QUAT_H_

#include <math.h>

/* ============================================================
 *        QUATERNION HAMILTON, W TRUOC, THAN (FRD) -> NED
 * ============================================================ */
#define INS_PI 3.14159265358979323846f

static inline void ins_qmul(const float a[4], const float b[4], float out[4])
{
    const float w = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
    const float x = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
    const float y = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
    const float z = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
    out[0] = w; out[1] = x; out[2] = y; out[3] = z;
}

static inline void ins_qnormalize(float q[4])
{
    const float n = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    const float k = 1.0f / n;
    q[0] *= k; q[1] *= k; q[2] *= k; q[3] *= k;
}

static inline void ins_qexp(const float phi[3], float q[4])
{
    const float a2 = phi[0] * phi[0] + phi[1] * phi[1] + phi[2] * phi[2];
    float c, s;
    if (a2 < 0.04f)
    {
        const float h2 = 0.25f * a2;
        c = 1.0f - h2 * (0.5f - h2 * (1.0f / 24.0f - h2 * (1.0f / 720.0f)));
        s = 0.5f * (1.0f - h2 * (1.0f / 6.0f - h2 * (1.0f / 120.0f - h2 * (1.0f / 5040.0f))));
    }
    else
    {
        const float a = sqrtf(a2);
        c = cosf(0.5f * a);
        s = sinf(0.5f * a) / a;
    }
    q[0] = c; q[1] = s * phi[0]; q[2] = s * phi[1]; q[3] = s * phi[2];
}

static inline float ins_exp_neg(float x)
{
    if (x < 0.01f)
        return 1.0f - x * (1.0f - x * (0.5f - x * (1.0f / 6.0f - x * (1.0f / 24.0f))));
    return expf(-x);
}

static inline void ins_qrot(const float q[4], float R[3][3])
{
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    R[0][0] = 1.0f - 2.0f * (y * y + z * z);
    R[0][1] = 2.0f * (x * y - w * z);
    R[0][2] = 2.0f * (x * z + w * y);
    R[1][0] = 2.0f * (x * y + w * z);
    R[1][1] = 1.0f - 2.0f * (x * x + z * z);
    R[1][2] = 2.0f * (y * z - w * x);
    R[2][0] = 2.0f * (x * z - w * y);
    R[2][1] = 2.0f * (y * z + w * x);
    R[2][2] = 1.0f - 2.0f * (x * x + y * y);
}

static inline float ins_wrap_pi(float a)
{
    while (a > INS_PI) a -= 2.0f * INS_PI;
    while (a <= -INS_PI) a += 2.0f * INS_PI;
    return a;
}

static inline void ins_q_to_euler(const float q[4], float *roll, float *pitch, float *yaw)
{
    float R[3][3];
    ins_qrot(q, R);
    float s = R[2][0];
    if (s > 1.0f) s = 1.0f;
    if (s < -1.0f) s = -1.0f;
    *roll = atan2f(R[2][1], R[2][2]);
    *pitch = -asinf(s);
    *yaw = atan2f(R[1][0], R[0][0]);
    if (*yaw <= -INS_PI) *yaw += 2.0f * INS_PI;
}

static inline void ins_euler_to_q(float roll, float pitch, float yaw, float q[4])
{
    const float cr = cosf(0.5f * roll), sr = sinf(0.5f * roll);
    const float cp = cosf(0.5f * pitch), sp = sinf(0.5f * pitch);
    const float cy = cosf(0.5f * yaw), sy = sinf(0.5f * yaw);
    q[0] = cy * cp * cr + sy * sp * sr;
    q[1] = cy * cp * sr - sy * sp * cr;
    q[2] = cy * sp * cr + sy * cp * sr;
    q[3] = sy * cp * cr - cy * sp * sr;
}

static inline void ins_cross(const float a[3], const float b[3], float out[3])
{
    const float x = a[1] * b[2] - a[2] * b[1];
    const float y = a[2] * b[0] - a[0] * b[2];
    const float z = a[0] * b[1] - a[1] * b[0];
    out[0] = x; out[1] = y; out[2] = z;
}

static inline void ins_mat_vec(const float M[3][3], const float v[3], float out[3])
{
    const float x = M[0][0] * v[0] + M[0][1] * v[1] + M[0][2] * v[2];
    const float y = M[1][0] * v[0] + M[1][1] * v[1] + M[1][2] * v[2];
    const float z = M[2][0] * v[0] + M[2][1] * v[1] + M[2][2] * v[2];
    out[0] = x; out[1] = y; out[2] = z;
}

static inline void ins_skew(const float a[3], float S[3][3])
{
    S[0][0] = 0.0f;  S[0][1] = -a[2]; S[0][2] = a[1];
    S[1][0] = a[2];  S[1][1] = 0.0f;  S[1][2] = -a[0];
    S[2][0] = -a[1]; S[2][1] = a[0];  S[2][2] = 0.0f;
}

static inline void ins_mat_mul(const float A[3][3], const float B[3][3], float C[3][3])
{
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            C[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j];
}

static inline float ins_mag_yaw(const float m[3], float roll, float pitch, float decl)
{
    const float cr = cosf(roll), sr = sinf(roll);
    const float cp = cosf(pitch), sp = sinf(pitch);
    const float my_r = cr * m[1] - sr * m[2];
    const float mz_r = sr * m[1] + cr * m[2];
    const float hx = cp * m[0] + sp * mz_r;
    return atan2f(-my_r, hx) + decl;
}

#endif
