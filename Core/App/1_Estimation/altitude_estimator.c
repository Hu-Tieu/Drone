/* ============================================================
 *   altitude_estimator.c - uoc luong do cao / van toc dung
 * ============================================================ */
#include "1_Estimation/altitude_estimator.h"
#include "flight_system.h"
#include "TOF/tof.h"
#include "Lib/math_utils.h"
#include "main.h"

/* ============================================================
 *                     ALTITUDE ESTIMATOR
 * ============================================================ */
void AltEst_Reset(AltitudeEstimator_t *e)
{
    if (e == NULL)
        return;

    e->h = 0.0f;
    e->v = 0.0f;
    e->accel_bias = 0.0f;
    e->initialized = 0U;
    e->valid = 0U;
    e->source = ALT_SRC_NONE;

    e->tof_last_seq = tof_sample_sequence;
    e->tof_last_ms = 0U;
    e->tof_reject_count = 0U;
    e->tof_rejected = 0U;
    e->tof_rej_h = 0.0f;
    e->tof_rej_ms = 0U;
    e->tof_height = 0.0f;
    e->corr_err = 0.0f;
    e->corr_left_s = 0.0f;
    e->tof_rej_start_ms = 0U;
    e->tof_height_ms = 0U;
    e->reanchor_count = 0U;

    e->baro_height = 0.0f;
    e->baro_offset = 0.0f;
    e->baro_offset_valid = 0U;
    e->baro_ready_ticks = 0U;
    e->baro_last_ms = 0U;

    e->reset_delta = 0.0f;
}

static inline float baro_pressure_to_altitude(float pressure_pa)
{
    return 44330.0f * (1.0f - powf(pressure_pa / 101325.0f, 0.1902949f));
}

static void alt_est_apply(AltitudeEstimator_t *e, float err, float tau, float dt_meas)
{
    const float k1 = 3.0f / tau;
    const float k2 = 3.0f / (tau * tau);
    const float k3 = 1.0f / (tau * tau * tau);

    e->h += k1 * err * dt_meas;
    e->v += k2 * err * dt_meas;
    e->accel_bias -= k3 * err * dt_meas;
    e->accel_bias = clampf(e->accel_bias, -ALT_EST_BIAS_MAX, ALT_EST_BIAS_MAX);
}

static void alt_est_reanchor(AltitudeEstimator_t *e, float h_new, uint32_t now)
{
    const float jump = h_new - e->h;
    e->h = h_new;
    e->v = 0.0f;
    e->accel_bias = 0.0f;
    e->corr_left_s = 0.0f;
    e->baro_offset += jump;
    e->reset_delta += jump;
    e->tof_reject_count = 0U;
    e->tof_rejected = 0U;
    e->tof_last_ms = now;
    e->reanchor_count++;
}

static void alt_est_reanchor_baro(AltitudeEstimator_t *e)
{
    const float h_new = e->baro_height + e->baro_offset;
    e->reset_delta += h_new - e->h;
    e->h = h_new;
    e->v = 0.0f;
    e->accel_bias = 0.0f;
    e->corr_left_s = 0.0f;
    e->reanchor_count++;
}

static void alt_est_correct(AltitudeEstimator_t *e, float h_meas, float tau, float dt_meas)
{
    dt_meas = clampf(dt_meas, 0.0f, tau / 3.0f);
    alt_est_apply(e, h_meas - e->h, tau, dt_meas);
}

void AltEst_Update(ControlSystem_t *sys)
{
    AltitudeEstimator_t *e = &sys->alt_est;
    const float dt = dt_or_nominal(sys->state.dt_velocity, 1.0f / (float)VELOCITY_LOOP_HZ);
    const uint32_t now = HAL_GetTick();

    if (sys->sensor.baro.seq != e->baro_last_seq)
    {
        e->baro_last_seq = sys->sensor.baro.seq;
        e->baro_last_ms = now;
    }
    const uint8_t baro_fresh = (uint8_t)((e->baro_last_ms != 0U) &&
                                         ((now - e->baro_last_ms) <= ALT_BARO_TIMEOUT_MS));

    /* ============================================================
     *                   1. Predict bang accel
     * ============================================================ */
    if (e->initialized != 0U)
    {
        const float a = clampf(sys->state.accel_world.z, -ALT_EST_ACCEL_LIMIT,
                               ALT_EST_ACCEL_LIMIT) - e->accel_bias;
        e->h += e->v * dt + 0.5f * a * dt * dt;
        e->v += a * dt;

        if (e->corr_left_s > 0.0f)
        {
            const float d = (e->corr_left_s < dt) ? e->corr_left_s : dt;
            alt_est_apply(e, e->corr_err, ALT_EST_TAU_TOF_S, d);
            e->corr_left_s -= d;
        }
    }

    /* ============================================================
     *                2. TOF (moi khi co mau moi)
     * ============================================================ */
    const uint16_t seq = tof_sample_sequence;
    if (seq != e->tof_last_seq)
    {
        e->tof_last_seq = seq;

        const float c = cosf(sys->estimator.phi.angle) * cosf(sys->estimator.theta.angle);
        const long d_mm = sys->sensor.distance;

        if (((seq & 0x8000U) != 0U) &&
            (d_mm >= ALT_TOF_MIN_MM) && (d_mm <= ALT_TOF_MAX_MM) &&
            (c >= ALT_TOF_MIN_COS))
        {
            const float h_tof = (float)d_mm * 0.001f * c;
            const float dt_meas = (e->tof_last_ms != 0U)
                ? (float)(now - e->tof_last_ms) * 0.001f : 0.0f;

            if (e->initialized == 0U)
            {
                e->h = h_tof;
                e->v = 0.0f;
                e->initialized = 1U;
                e->tof_last_ms = now;
                e->tof_rejected = 0U;
                e->corr_left_s = 0.0f;
            }
            else
            {
                const float since = (float)(now - e->tof_last_ms) * 0.001f;
                const float gate = ALT_TOF_GATE_M + ALT_TOF_GATE_GROW_M_S * since;

                if (fabsf(h_tof - e->h) <= gate)
                {
                    e->tof_reject_count = 0U;
                    e->tof_rejected = 0U;
                    e->corr_err = h_tof - e->h;
                    e->corr_left_s = clampf(dt_meas, 0.0f, ALT_EST_TAU_TOF_S / 3.0f);
                    e->tof_last_ms = now;
                }
                else
                {
                    if (e->tof_rejected == 0U)
                        e->tof_rej_start_ms = now;

                    uint8_t consistent = 0U;
                    uint8_t continuous = 0U;
                    if ((e->tof_reject_count > 0U) && (e->tof_rej_ms != 0U))
                    {
                        const float dts = (float)(now - e->tof_rej_ms) * 0.001f;
                        if ((dts > 0.0f) && (dts < 0.5f))
                        {
                            const float slope = (h_tof - e->tof_rej_h) / dts;
                            consistent = (uint8_t)(fabsf(slope - e->v) <= ALT_TOF_SLOPE_TOL_M_S);
                            continuous = (uint8_t)(fabsf(h_tof - e->tof_rej_h) <= ALT_TOF_STEP_MAX_M);
                        }
                    }
                    e->tof_reject_count = (consistent != 0U)
                        ? (uint8_t)(e->tof_reject_count + 1U) : 1U;
                    e->tof_rej_h = h_tof;
                    e->tof_rej_ms = now;
                    e->tof_rejected = 1U;

                    if (e->tof_reject_count > ALT_TOF_JUMP_CONFIRM)
                    {
                        const float jump = h_tof - e->h;
                        e->h += jump;
                        e->baro_offset += jump;
                        e->reset_delta += jump;
                        e->tof_reject_count = 0U;
                        e->tof_rejected = 0U;
                        e->corr_left_s = 0.0f;
                        e->tof_last_ms = now;
                    }
                    else if ((continuous != 0U) &&
                             ((now - e->tof_rej_start_ms) >= ALT_TOF_REANCHOR_MS))
                    {
                        alt_est_reanchor(e, h_tof, now);
                    }
                }
            }
            e->tof_height = h_tof;
            e->tof_height_ms = now;
        }
    }

    /* ============================================================
     *                    2b. Kiem tra hop ly
     * ============================================================ */
    const uint8_t tof_ref = (uint8_t)((e->tof_height_ms != 0U) && ((now - e->tof_height_ms) <= 300U));
    const uint8_t baro_ref = (uint8_t)((e->baro_offset_valid != 0U) && (baro_fresh != 0U));
    const uint8_t h_low = (uint8_t)((e->h < ALT_EST_H_MIN_M) && ((tof_ref != 0U) || (baro_ref == 0U)));
    if ((e->initialized != 0U) && ((h_low != 0U) || (fabsf(e->v) > ALT_EST_V_MAX_M_S)))
    {
        if (tof_ref != 0U)
            alt_est_reanchor(e, e->tof_height, now);
        else if (baro_ref != 0U)
            alt_est_reanchor_baro(e);
        else
        {
            e->initialized = 0U;
            e->reanchor_count++;
        }
    }

    const uint8_t tof_healthy = (e->initialized != 0U) && (e->tof_last_ms != 0U) &&
                                ((now - e->tof_last_ms) <= ALT_TOF_TIMEOUT_MS);

    /* ============================================================
     *                          3. Baro
     * ============================================================ */
    const float p = sys->state.baro_altitude;
    uint8_t baro_ready = 0U;
    if ((baro_fresh != 0U) && (p > 30000.0f) && (p < 120000.0f))
    {
        if (e->baro_ready_ticks < ALT_BARO_READY_TICKS)
            e->baro_ready_ticks++;
        baro_ready = (e->baro_ready_ticks >= ALT_BARO_READY_TICKS);
        e->baro_height = baro_pressure_to_altitude(p);
    }
    else
    {
        if ((e->baro_ready_ticks != 0U) && (baro_fresh == 0U) && (e->baro_stale_count < 0xFFFFU))
            e->baro_stale_count++;
        e->baro_ready_ticks = 0U;
    }

    if (baro_ready != 0U)
    {
        if (e->initialized == 0U)
        {
            e->h = 0.0f;
            e->v = 0.0f;
            e->baro_offset = -e->baro_height;
            e->baro_offset_valid = 1U;
            e->initialized = 1U;
        }
        else if (tof_healthy != 0U)
        {
            const float off = e->h - e->baro_height;
            if (e->baro_offset_valid == 0U)
            {
                e->baro_offset = off;
                e->baro_offset_valid = 1U;
            }
            else
            {
                e->baro_offset += ALT_BARO_OFFSET_ALPHA * (off - e->baro_offset);
            }
        }
        else if (e->baro_offset_valid != 0U)
        {
            alt_est_correct(e, e->baro_height + e->baro_offset, ALT_EST_TAU_BARO_S, dt);
        }
    }

    /* ============================================================
     *                       4. Trang thai
     * ============================================================ */
    if (tof_healthy != 0U)
        e->source = ALT_SRC_TOF;
    else if ((baro_ready != 0U) && (e->baro_offset_valid != 0U))
        e->source = ALT_SRC_BARO;
    else
        e->source = ALT_SRC_NONE;

    e->valid = (uint8_t)((e->initialized != 0U) && (e->source != ALT_SRC_NONE));
}
