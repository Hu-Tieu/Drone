#include "1_Estimation/attitude_source.h"
#include "1_Estimation/ins_app.h"
#include "1_Estimation/ins_quat.h"
#include "6_Runtime/timebase.h"
#include "Lib/math_utils.h"
#include <string.h>
#include <math.h>

/* ============================================================
 *                           RESET
 * ============================================================ */
void AttSrc_Reset(AttSrc_t *s)
{
    memset(s, 0, sizeof(*s));
    s->src = ATT_SRC_CF;
}

/* ============================================================
 *                      INS OUTPUT REFRESH
 * ============================================================ */
void AttSrc_OnInsSample(AttSrc_t *s, const DroneState_t *state)
{
    const InsAppStatus_t *st = InsApp_Status();
    if (st->run_id != s->run_id)
    {
        s->run_id = st->run_id;
        s->has_ins = 0U;
    }
    if (st->state != INS_ST_RUN || InsApp_Busy())
        return;

    const uint32_t c0 = Timebase_Cycles();
    InsNom_t x;
    uint32_t t_out;
    InsHz_Output(InsApp_Horizon(), &x, &t_out);
    if (!(isfinite(x.p[2]) && isfinite(x.v[2])))
        return;
    float r, p, y;
    ins_q_to_euler(x.q, &r, &p, &y);
    if (!(isfinite(r) && isfinite(p) && isfinite(y)))
        return;
    s->ins[0] = wrap_pi(r + state->euler_offset.x);
    s->ins[1] = wrap_pi(p + state->euler_offset.y);
    s->ins[2] = wrap_pi(y);
    const InsHz_t *hz = InsApp_Horizon();
    s->ins_pd = x.p[2];
    s->ins_vd = x.v[2];
    s->ins_pn = x.p[0];
    s->ins_pe = x.p[1];
    s->ins_vn = x.v[0];
    s->ins_ve = x.v[1];
    s->gnd_pd = hz->ekf.p_d_gnd;
    s->has_gnd = hz->ekf.has_gnd;
    s->has_ins = 1U;
    s->cyc_last = Timebase_Cycles() - c0;
    if (s->cyc_last > s->cyc_max)
        s->cyc_max = s->cyc_last;
}

/* ============================================================
 *                 SELECT + BUMPLESS TRANSFER
 * ============================================================ */
void AttSrc_Apply(AttSrc_t *s, DroneState_t *state, const AttitudeEstimator_t *cf, float dt)
{
    const InsAppStatus_t *st = InsApp_Status();
    const uint8_t ins_ok = (uint8_t)((st->state == INS_ST_RUN) && (s->has_ins != 0U) &&
                                     (st->run_id == s->run_id) &&
                                     ((st->flags & INS_FLAG_CF_ONLY) == 0U));
    const uint8_t want = ins_ok ? ATT_SRC_INS : ATT_SRC_CF;

    float src[3];
    if (want == ATT_SRC_INS)
    {
        src[0] = s->ins[0]; src[1] = s->ins[1]; src[2] = s->ins[2];
    }
    else
    {
        src[0] = wrap_pi(cf->phi.angle + state->euler_offset.x);
        src[1] = wrap_pi(cf->theta.angle + state->euler_offset.y);
        src[2] = wrap_pi(cf->psi.angle);
    }

    if (want != s->src)
    {
        if (s->has_out)
            for (int i = 0; i < 3; i++)
                s->off[i] = wrap_pi(s->out[i] - src[i]);
        s->src = want;
        s->n_switch++;
        InsApp_SetCtrlActive((uint8_t)(want == ATT_SRC_INS));
    }

    if (dt > 0.0f)
    {
        const float k = clampf(1.0f - dt / ATT_SRC_BLEND_TAU_S, 0.0f, 1.0f);
        for (int i = 0; i < 3; i++)
            s->off[i] *= k;
    }

    for (int i = 0; i < 3; i++)
        s->out[i] = wrap_pi(src[i] + s->off[i]);
    s->has_out = 1U;

    state->euler.x = s->out[0];
    state->euler.y = s->out[1];
    state->euler.z = s->out[2];
}
