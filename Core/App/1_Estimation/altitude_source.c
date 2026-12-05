#include "1_Estimation/altitude_source.h"
#include "1_Estimation/ins_ekf/ins_app.h"
#include "Lib/math_utils.h"
#include <string.h>

/* ============================================================
 *                           RESET
 * ============================================================ */
void AltSrc_Reset(AltSrc_t *s)
{
    memset(s, 0, sizeof(*s));
    s->src = ALT_SRC_EST;
}

/* ============================================================
 *                      INS USABLE FOR ALT
 * ============================================================ */
static uint8_t aid_fresh(const InsAppStatus_t *st, uint8_t k)
{
    return (uint8_t)((st->t_in[k] != 0U) &&
                     ((uint32_t)(st->t_last_imu - st->t_in[k]) <= ALT_SRC_AID_MAX_TICKS));
}

uint8_t AltSrc_InsUsable(const AttSrc_t *a)
{
    const InsAppStatus_t *st = InsApp_Status();
    return (uint8_t)((st->state == INS_ST_RUN) && (a->has_ins != 0U) &&
                     (st->run_id == a->run_id) &&
                     (((st->use_mask & (1U << INS_TOF)) == 0U) || (a->has_gnd != 0U)) &&
                     ((aid_fresh(st, INS_IN_BARO) != 0U) || (aid_fresh(st, INS_IN_TOF) != 0U)));
}

/* ============================================================
 *                 SELECT + BUMPLESS TRANSFER
 * ============================================================ */
void AltSrc_Update(AltSrc_t *s, AltitudeEstimator_t *e, const AttSrc_t *a, float dt)
{
    const uint8_t want = ((InsApp_AltWanted() != 0U) && (AltSrc_InsUsable(a) != 0U))
                         ? ALT_SRC_INS : ALT_SRC_EST;

    float h, v, d = 0.0f;
    uint8_t valid;
    if (want == ALT_SRC_INS)
    {
        const float gnd = (a->has_gnd != 0U) ? a->gnd_pd : 0.0f;
        if ((s->src == ALT_SRC_INS) && (s->has_gnd_ref != 0U) && (s->ins_run_id == a->run_id))
            d = gnd - s->gnd_ref;
        s->gnd_ref = gnd;
        s->has_gnd_ref = 1U;
        s->ins_run_id = a->run_id;
        h = gnd - a->ins_pd;
        v = -a->ins_vd;
        valid = 1U;
    }
    else
    {
        d = e->reset_delta;
        s->has_gnd_ref = 0U;
        h = e->h;
        v = e->v;
        valid = e->valid;
    }
    e->reset_delta = 0.0f;

    if (want != s->src)
    {
        if ((s->has_out != 0U) && (s->valid != 0U) && (valid != 0U))
        {
            d = h - s->h;
            s->v_off = s->v - v;
        }
        else
        {
            d = 0.0f;
            s->v_off = 0.0f;
        }
        s->src = want;
        s->n_switch++;
    }
    s->reset_delta += d;

    if (dt > 0.0f)
        s->v_off *= clampf(1.0f - dt / ALT_SRC_BLEND_TAU_S, 0.0f, 1.0f);

    s->h = h;
    s->v = v + s->v_off;
    s->valid = valid;
    s->has_out = 1U;
}
