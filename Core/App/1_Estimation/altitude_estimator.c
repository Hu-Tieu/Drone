/* =====================================================================
 * altitude_estimator.c - uoc luong do cao / van toc dung
 *   Tan so  : 100 Hz (VELOCITY_LOOP_HZ); ToF 20 Hz, baro 50 Hz
 *   Vao     : state.accel_world.z, sensor.distance (ToF), state.baro_altitude
 *   Ra      : sys->alt_est (h, v, nguon, valid)
 *   Goi boi : 6_Runtime/task_table.c -> gyro_process_sample (sau Convert_BodyToWorld)
 * ===================================================================== */
#include "1_Estimation/altitude_estimator.h"
#include "flight_system.h"
#include "TOF/tof.h"
#include "Lib/math_utils.h"
#include "main.h"

/* =========================================================
 *                ALTITUDE ESTIMATOR
 *  Predict 100 Hz bang accel_world.z, sua bang TOF (5 Hz, tre ~0.1-0.2 s)
 *  hoac baro (du phong khi TOF mat/ngoai tam). Complementary bac 3:
 *    k1 = 3/tau, k2 = 3/tau^2, k3 = 1/tau^3  (3 cuc tai -1/tau)
 * ========================================================= */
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

    e->tof_last_seq = tof_sample_sequence;   /* bo qua mau cu tu truoc reset */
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

    e->reset_delta = 0.0f;
}

static inline float baro_pressure_to_altitude(float pressure_pa)
{
    /* Cong thuc khi quyen chuan (ISA), du cho do cao tuong doi */
    return 44330.0f * (1.0f - powf(pressure_pa / 101325.0f, 0.1902949f));
}

static void alt_est_apply(AltitudeEstimator_t *e, float err, float tau, float dt_meas)
{
    const float k1 = 3.0f / tau;
    const float k2 = 3.0f / (tau * tau);
    const float k3 = 1.0f / (tau * tau * tau);

    e->h += k1 * err * dt_meas;
    e->v += k2 * err * dt_meas;
    /* accel doc cao (+bias) -> h vuot -> err < 0 -> bias tang */
    e->accel_bias -= k3 * err * dt_meas;
    e->accel_bias = clampf(e->accel_bias, -ALT_EST_BIAS_MAX, ALT_EST_BIAS_MAX);
}

/* Dat lai h theo phep do tin duoc (estimator da troi). Setpoint giu do cao dich cung
 * luong qua reset_delta -> vong do cao khong bi giat. */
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

static void alt_est_correct(AltitudeEstimator_t *e, float h_meas, float tau, float dt_meas)
{
    /* k1 * dt <= 1 de khong vot qua phep do */
    dt_meas = clampf(dt_meas, 0.0f, tau / 3.0f);
    alt_est_apply(e, h_meas - e->h, tau, dt_meas);
}

void AltEst_Update(ControlSystem_t *sys)
{
    AltitudeEstimator_t *e = &sys->alt_est;
    const float dt = dt_or_nominal(sys->state.dt_velocity, 1.0f / (float)VELOCITY_LOOP_HZ);
    const uint32_t now = HAL_GetTick();

    /* ---------- 1. Predict bang accel ---------- */
    if (e->initialized != 0U)
    {
        const float a = clampf(sys->state.accel_world.z, -ALT_EST_ACCEL_LIMIT,
                               ALT_EST_ACCEL_LIMIT) - e->accel_bias;
        e->h += e->v * dt + 0.5f * a * dt * dt;
        e->v += a * dt;

        /* Rai phan sua cua mau TOF cuoi deu theo thoi gian (tong luong sua nhu cu) */
        if (e->corr_left_s > 0.0f)
        {
            const float d = (e->corr_left_s < dt) ? e->corr_left_s : dt;
            alt_est_apply(e, e->corr_err, ALT_EST_TAU_TOF_S, d);
            e->corr_left_s -= d;
        }
    }

    /* ---------- 2. TOF (moi khi co mau moi) ----------
     * tof_sample_sequence: bit 15 = mau hop le, bit 0-14 doi moi lan do */
    const uint16_t seq = tof_sample_sequence;
    if (seq != e->tof_last_seq)
    {
        e->tof_last_seq = seq;

        /* Goc nghieng that (chua tru trim), giong tilt_compensated_thrust */
        const float c = cosf(sys->estimator.phi.angle) * cosf(sys->estimator.theta.angle);
        const long d_mm = sys->sensor.distance;

        if (((seq & 0x8000U) != 0U) && (tof_enabled != 0U) &&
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
                /* Cong noi rong dan theo thoi gian tu mau tot cuoi (estimator chi chay
                 * bang accel trong luc do nen sai so tang dan) */
                const float since = (float)(now - e->tof_last_ms) * 0.001f;
                const float gate = ALT_TOF_GATE_M + ALT_TOF_GATE_GROW_M_S * since;

                if (fabsf(h_tof - e->h) <= gate)
                {
                    e->tof_reject_count = 0U;
                    e->tof_rejected = 0U;
                    /* Khong sua 1 cuc: rai deu trong khoang thoi gian toi mau sau
                     * (~dt_meas). Mau moi thay the phan con lai (sai so moi da gom no) */
                    e->corr_err = h_tof - e->h;
                    e->corr_left_s = clampf(dt_meas, 0.0f, ALT_EST_TAU_TOF_S / 3.0f);
                    e->tof_last_ms = now;
                }
                else
                {
                    /* Ngoai cong: gai, TOF do nham (tuong / vat khac), hoac doi dia hinh.
                     * Chi chap nhan muc moi khi cac mau bi loai lien tiep chuyen dong
                     * KHOP van toc uoc luong tu accel. TOF dung yen trong khi drone dang
                     * ha (loi 23/11) -> khong khop -> khong bao gio duoc nhan. */
                    if (e->tof_rejected == 0U)
                        e->tof_rej_start_ms = now;      /* bat dau chuoi bi loai */

                    uint8_t consistent = 0U;      /* doc TOF khop van toc accel */
                    uint8_t continuous = 0U;      /* 2 mau TOF lien mach voi nhau */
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
                        /* Muc moi khop chuyen dong: dich h, giu v (setpoint dich theo) */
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
                        /* TOF on dinh nhung bi loai qua lau: chinh v (tu accel) da troi
                         * nen kiem tra "khop van toc" khong bao gio dat -> neo lai */
                        alt_est_reanchor(e, h_tof, now);
                    }
                }
            }
            e->tof_height = h_tof;
            e->tof_height_ms = now;
        }
    }

    /* ---------- 2b. Kiem tra hop ly ----------
     * h duoi mat dat / |v| qua lon: estimator hong (accel lech, TOF bi loai lau).
     * Neo lai theo TOF moi (< 0.3 s) neu co, khong thi baro, khong thi bo khoi tao. */
    if ((e->initialized != 0U) &&
        ((e->h < ALT_EST_H_MIN_M) || (fabsf(e->v) > ALT_EST_V_MAX_M_S)))
    {
        if ((e->tof_height_ms != 0U) && ((now - e->tof_height_ms) <= 300U))
            alt_est_reanchor(e, e->tof_height, now);
        else if (e->baro_offset_valid != 0U)
            alt_est_reanchor(e, e->baro_height + e->baro_offset, now);
        else
        {
            e->initialized = 0U;          /* mau TOF / baro tiep theo khoi tao lai */
            e->reanchor_count++;
        }
    }

    const uint8_t tof_healthy = (e->initialized != 0U) && (e->tof_last_ms != 0U) &&
                                ((now - e->tof_last_ms) <= ALT_TOF_TIMEOUT_MS);

    /* ---------- 3. Baro ----------
     * state.baro_altitude dang chua AP SUAT da loc [Pa] (Barometer_LPF) */
    const float p = sys->state.baro_altitude;
    uint8_t baro_ready = 0U;
    if ((p > 30000.0f) && (p < 120000.0f))
    {
        if (e->baro_ready_ticks < ALT_BARO_READY_TICKS)
            e->baro_ready_ticks++;
        baro_ready = (e->baro_ready_ticks >= ALT_BARO_READY_TICKS);
        e->baro_height = baro_pressure_to_altitude(p);
    }
    else
    {
        e->baro_ready_ticks = 0U;
    }

    if (baro_ready != 0U)
    {
        if (e->initialized == 0U)
        {
            /* Chua co TOF: lay vi tri hien tai lam h = 0 */
            e->h = 0.0f;
            e->v = 0.0f;
            e->baro_offset = -e->baro_height;
            e->baro_offset_valid = 1U;
            e->initialized = 1U;
        }
        else if (tof_healthy != 0U)
        {
            /* TOF tot: bam offset baro de san sang du phong */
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

    /* ---------- 4. Trang thai ---------- */
    if (tof_healthy != 0U)
        e->source = ALT_SRC_TOF;
    else if ((baro_ready != 0U) && (e->baro_offset_valid != 0U))
        e->source = ALT_SRC_BARO;
    else
        e->source = ALT_SRC_NONE;

    e->valid = (uint8_t)((e->initialized != 0U) && (e->source != ALT_SRC_NONE));
}
