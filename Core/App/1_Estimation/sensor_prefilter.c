/* ============================================================
 *  sensor_prefilter.c - bu nhiet + loc thong thap cam bien
 * ============================================================ */
#include "1_Estimation/sensor_prefilter.h"
#include "flight_system.h"

/* ============================================================
 *                        Bu nhiet IMU
 * ============================================================ */
static float    g_tcomp_T = 0.0f;
static uint16_t g_tcomp_seq = 0U;
static uint8_t  g_tcomp_valid = 0U;
static uint8_t  g_bypass = 0U;

void Prefilter_SetBypass(uint8_t mask)
{
    g_bypass = (uint8_t)(mask & PREFILTER_BYPASS_ALL);
}

uint8_t Prefilter_GetBypass(void)
{
    return g_bypass;
}

void Prefilter_ApplyTempComp(ControlSystem_t *sys, uint8_t imu_mode)
{
    IMU_Data_t *imu;
    float dT;

    if (sys == NULL)
        return;
    imu = &sys->sensor.imu;

    if (imu->temp_seq != g_tcomp_seq)
    {
        const float T = imu->temp_c;
        g_tcomp_seq = imu->temp_seq;
        if ((T > TEMP_COMP_T_MIN_C) && (T < TEMP_COMP_T_MAX_C))
        {
            if (g_tcomp_valid == 0U)
            {
                g_tcomp_T = T;
                g_tcomp_valid = 1U;
            }
            else
            {
                g_tcomp_T += TEMP_COMP_T_LPF_K * (T - g_tcomp_T);
            }
        }
    }

    if ((FilterParams_Get()->temp_comp == 0U) || (g_tcomp_valid == 0U) ||
        ((g_bypass & PREFILTER_BYPASS_TEMPCOMP) != 0U))
        return;

    dT = g_tcomp_T - TEMP_COMP_T0_C;
    imu->gx -= TEMP_COMP_GX_RAD_S_PER_C * dT;
    imu->gy -= TEMP_COMP_GY_RAD_S_PER_C * dT;
    imu->gz -= TEMP_COMP_GZ_RAD_S_PER_C * dT;
    if (imu_mode >= 1U)
    {
        imu->ax -= TEMP_COMP_AX_M_S2_PER_C * dT;
        imu->ay -= TEMP_COMP_AY_M_S2_PER_C * dT;
        imu->az -= TEMP_COMP_AZ_M_S2_PER_C * dT;
    }
}

float Prefilter_GetTempC(void)
{
    return (g_tcomp_valid != 0U) ? g_tcomp_T : NAN;
}

uint8_t Prefilter_TempCompReady(void)
{
    return g_tcomp_valid;
}

void Prefilter_Gyro(DroneSensor_t *sensor,DroneState_t *state, GyroLPF_t *gyro_lpf)
{
    /* ============================================================
     *                        1. RAW GYRO
     * ============================================================ */

    float gx_raw = sensor->imu.gx;
    float gy_raw = sensor->imu.gy;
    float gz_raw = sensor->imu.gz;

    /* ============================================================
     *                     2. LOW-PASS FILTER
     * ============================================================ */
    float gx_f = LPF_SecondOrder_Update(&gyro_lpf->p, gx_raw);
    float gy_f = LPF_SecondOrder_Update(&gyro_lpf->q, gy_raw);
    float gz_f = LPF_SecondOrder_Update(&gyro_lpf->r, gz_raw);
    if ((g_bypass & PREFILTER_BYPASS_GYRO) != 0U)
    {
        gx_f = gx_raw;
        gy_f = gy_raw;
        gz_f = gz_raw;
    }

    state->omega_body.x = gx_f - state->rate_offset.x;
    state->omega_body.y = gy_f - state->rate_offset.y;
    state->omega_body.z = gz_f - state->rate_offset.z;
}

void Prefilter_Accel(DroneSensor_t *sensor,DroneState_t *state, AccelLPF_t *accel_lpf)
{
    /* ============================================================
     *                        1. RAW ACCEL
     * ============================================================ */

     float ax = sensor->imu.ax;
     float ay = sensor->imu.ay;
     float az = sensor->imu.az;
    /* ============================================================
     *                     2. LOW-PASS FILTER
     * ============================================================ */
    {
        const float fx = LPF_FirstOrder_Update(&accel_lpf->ax, ax);
        const float fy = LPF_FirstOrder_Update(&accel_lpf->ay, ay);
        const float fz = LPF_FirstOrder_Update(&accel_lpf->az, az);
        if ((g_bypass & PREFILTER_BYPASS_ACCEL) == 0U)
        {
            ax = fx;
            ay = fy;
            az = fz;
        }
    }

    state->accel_body.x = ax - state->accel_offset.x;
    state->accel_body.y = ay - state->accel_offset.y;
    state->accel_body.z = az - state->accel_offset.z;

    state->gravity_est = (sensor->imu.g_est > 0.1f) ? sensor->imu.g_est : GRAVITY;
}

void Prefilter_Mag(DroneSensor_t *sensor,DroneState_t *state, MagLPF_t *mag_lpf)
{
    /* ============================================================
     *                         1. RAW MAG
     * ============================================================ */

    float mx = sensor->imu.mx;
    float my = sensor->imu.my;
    float mz = sensor->imu.mz;

    /* ============================================================
     *                     2. LOW-PASS FILTER
     * ============================================================ */
    {
        const float fx = LPF_FirstOrder_Update(&mag_lpf->mx, mx);
        const float fy = LPF_FirstOrder_Update(&mag_lpf->my, my);
        const float fz = LPF_FirstOrder_Update(&mag_lpf->mz, mz);
        if ((g_bypass & PREFILTER_BYPASS_MAG) == 0U)
        {
            mx = fx;
            my = fy;
            mz = fz;
        }
    }

    state->mag.x = mx;
    state->mag.y = my;
    state->mag.z = mz;
}
void Prefilter_Baro(DroneSensor_t *sensor,DroneState_t *state, FirstOrderLPF_t *baro_lpf)
{
    static uint16_t s_last_seq = 0U;
    if (sensor->baro.seq == s_last_seq)
    {
        return;
    }
    s_last_seq = sensor->baro.seq;
    float alt_raw = sensor->baro.pressure;
    float alt_f = LPF_FirstOrder_Update(baro_lpf, alt_raw);
    state->baro_altitude = ((g_bypass & PREFILTER_BYPASS_BARO) != 0U) ? alt_raw : alt_f;
}
