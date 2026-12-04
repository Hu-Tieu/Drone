/* ============================================================
 * position_hold.c - GPS-hold: P vi tri + PI van toc NE -> goc
 * ============================================================ */
#include "3_Control/position_hold.h"
#include "flight_system.h"
#include "Lib/math_utils.h"
#include "1_Estimation/ins_app.h"
#include "Config/flight_params.h"
#include "5_Supervisor/flight_mode.h"
#include <math.h>
#include <string.h>

static volatile uint8_t ph_cmd_on = 0U;

/* ============================================================
 *                           RESET
 * ============================================================ */
void PosHold_Reset(PosHold_t *h)
{
    memset(h, 0, sizeof(*h));
    h->blend = 1.0f;
}

uint8_t PosHold_Command(uint8_t on)
{
    ph_cmd_on = (uint8_t)(on != 0U);
    return 1U;
}

uint8_t PosHold_Flags(const PosHold_t *h)
{
    return (uint8_t)((h->enabled ? POS_FLAG_ENABLED : 0U) |
                     (h->engaged ? POS_FLAG_ENGAGED : 0U) |
                     (h->valid ? POS_FLAG_VALID : 0U) |
                     (h->override ? POS_FLAG_OVERRIDE : 0U) |
                     (h->releasing ? POS_FLAG_RELEASING : 0U) |
                     (h->wait_still ? POS_FLAG_WAIT_STILL : 0U) |
                     (h->allow ? POS_FLAG_ALLOW : 0U));
}

/* ============================================================
 *                    NGUON p, v NGANG (EKF19)
 * ============================================================ */
static uint8_t ph_source(ControlSystem_t *sys, PosHold_t *h)
{
    const InsAppStatus_t *st = InsApp_Status();
    const AttSrc_t *a = &sys->att_src;
    uint8_t why = 0U;

    if (InsApp_NavGps() == 0U)
        why |= POS_WHY_NOT_GPS_NAV;
    if ((st->state != INS_ST_RUN) || (a->has_ins == 0U) || (st->run_id != a->run_id) ||
        ((st->flags & (INS_FLAG_NOAID | INS_FLAG_NAN)) != 0U))
        why |= POS_WHY_INS;
    if ((st->t_in[INS_IN_GPS] == 0U) ||
        ((uint32_t)(st->t_last_imu - st->t_in[INS_IN_GPS]) > POS_GPS_FRESH_T01))
        why |= POS_WHY_GPS_STALE;
    if (sys->gps_nav.gps_ok == 0U)
        why |= POS_WHY_GPS_BAD;
    if (!(isfinite(a->ins_pn) && isfinite(a->ins_pe) && isfinite(a->ins_vn) && isfinite(a->ins_ve)))
        why |= POS_WHY_NOT_FINITE;

    if ((why & (POS_WHY_INS | POS_WHY_NOT_FINITE)) == 0U)
    {
        if ((h->has_prev != 0U) && (h->run_id == a->run_id))
        {
            const float dn = a->ins_pn - h->p_prev[0];
            const float de = a->ins_pe - h->p_prev[1];
            if ((fabsf(dn) > POS_JUMP_M) || (fabsf(de) > POS_JUMP_M))
            {
                h->sp[0] += dn;
                h->sp[1] += de;
                h->n_jump++;
            }
        }
        h->p_prev[0] = a->ins_pn;
        h->p_prev[1] = a->ins_pe;
        h->has_prev = 1U;
        h->run_id = a->run_id;
        h->p[0] = a->ins_pn;
        h->p[1] = a->ins_pe;
        h->v[0] = a->ins_vn;
        h->v[1] = a->ins_ve;
    }
    else
    {
        h->has_prev = 0U;
    }
    h->why = (uint8_t)(h->why & (POS_WHY_NO_ALT_HOLD | POS_WHY_NOT_FLYING));
    h->why |= why;
    return (uint8_t)(why == 0U);
}

/* ============================================================
 *                        THOAT / NHA GOC
 * ============================================================ */
static void ph_release_now(ControlSystem_t *sys, PosHold_t *h)
{
    h->releasing = 0U;
    sys->signals.pos_hold_active = 0U;
    sys->signals.angle_sp.roll = sys->signals.roll_manual;
    sys->signals.angle_sp.pitch = sys->signals.pitch_manual;
}

static void ph_disengage(ControlSystem_t *sys, PosHold_t *h, uint8_t ramp)
{
    if (h->engaged == 0U)
        return;
    h->engaged = 0U;
    h->i_v[0] = 0.0f;
    h->i_v[1] = 0.0f;
    h->v_sp[0] = 0.0f;
    h->v_sp[1] = 0.0f;
    h->n_release++;
    if (ramp != 0U)
    {
        h->releasing = 1U;
        h->release_t = 0.0f;
        h->roll_rel = sys->signals.angle_sp.roll;
        h->pitch_rel = sys->signals.angle_sp.pitch;
        return;
    }
    ph_release_now(sys, h);
}

static void ph_release_step(ControlSystem_t *sys, PosHold_t *h, float dt, uint8_t airborne)
{
    if (h->releasing == 0U)
        return;
    if ((airborne == 0U) || (h->override != 0U))
    {
        ph_release_now(sys, h);
        return;
    }
    h->release_t += dt;
    const float f = h->release_t / POS_RELEASE_S;
    if (f >= 1.0f)
    {
        ph_release_now(sys, h);
        return;
    }
    sys->signals.angle_sp.roll = h->roll_rel + f * (sys->signals.roll_manual - h->roll_rel);
    sys->signals.angle_sp.pitch = h->pitch_rel + f * (sys->signals.pitch_manual - h->pitch_rel);
}

static void ph_engage(ControlSystem_t *sys, PosHold_t *h)
{
    h->engaged = 1U;
    h->releasing = 0U;
    h->wait_still = 0U;
    h->sp[0] = h->p[0];
    h->sp[1] = h->p[1];
    h->i_v[0] = 0.0f;
    h->i_v[1] = 0.0f;
    h->blend = 0.0f;
    h->roll_rel = sys->signals.angle_sp.roll;
    h->pitch_rel = sys->signals.angle_sp.pitch;
    h->n_engage++;
    sys->signals.pos_hold_active = 1U;
}

static void ph_out(const ControlSystem_t *sys, PosHold_t *h)
{
    h->roll = sys->signals.angle_sp.roll;
    h->pitch = sys->signals.angle_sp.pitch;
}

/* ============================================================
 *                           UPDATE
 * ============================================================ */
void PosHold_Update(ControlSystem_t *sys, uint8_t allow, uint8_t airborne)
{
    PosHold_t *h = &sys->pos_hold;
    ControlSignals_t *sig = &sys->signals;
    const float dt = dt_or_nominal(sys->state.dt_velocity, 1.0f / (float)VELOCITY_LOOP_HZ);
    const float g = (sys->sensor.imu.g_est > 0.1f) ? sys->sensor.imu.g_est : GRAVITY;

    if (FlightMode_Get() == SYSTEM_MODE_SAFETY)
        ph_cmd_on = 0U;
    h->enabled = ph_cmd_on;
    h->allow = allow;
    h->why = 0U;
    if (sys->alt_hold.engaged == 0U)
        h->why |= POS_WHY_NO_ALT_HOLD;
    if (airborne == 0U)
        h->why |= POS_WHY_NOT_FLYING;
    h->valid = ph_source(sys, h);

    const float dead = POS_STICK_DEADBAND * FlightParams_Get()->max_tilt_rad;
    h->override = (uint8_t)((fabsf(sig->roll_manual) > dead) || (fabsf(sig->pitch_manual) > dead));

    const uint8_t want = (uint8_t)((h->enabled != 0U) && (allow != 0U) && (h->valid != 0U) &&
                                   (sys->alt_hold.engaged != 0U) && (airborne != 0U));

    if ((want == 0U) || (h->override != 0U))
    {
        ph_disengage(sys, h, (uint8_t)((want == 0U) && (h->override == 0U) && (airborne != 0U)));
        h->wait_still = (uint8_t)((want != 0U) && (h->override != 0U));
        ph_release_step(sys, h, dt, airborne);
        ph_out(sys, h);
        return;
    }

    if (h->engaged == 0U)
    {
        h->wait_still = 1U;
        if ((fabsf(h->v[0]) > POS_REENGAGE_V) || (fabsf(h->v[1]) > POS_REENGAGE_V))
        {
            ph_release_step(sys, h, dt, airborne);
            ph_out(sys, h);
            return;
        }
        ph_engage(sys, h);
    }

    /* ============================================================
     *              Vi tri (P) -> van toc dat NE
     * ============================================================ */
    h->sp[0] = clampf(h->sp[0], h->p[0] - POS_SP_LEASH_M, h->p[0] + POS_SP_LEASH_M);
    h->sp[1] = clampf(h->sp[1], h->p[1] - POS_SP_LEASH_M, h->p[1] + POS_SP_LEASH_M);
    float vn = POS_KP * (h->sp[0] - h->p[0]);
    float ve = POS_KP * (h->sp[1] - h->p[1]);
    const float vmag = sqrtf(vn * vn + ve * ve);
    if (vmag > POS_VMAX)
    {
        vn *= POS_VMAX / vmag;
        ve *= POS_VMAX / vmag;
    }
    h->v_sp[0] = vn;
    h->v_sp[1] = ve;

    /* ============================================================
     *            Van toc (PI) -> gia toc NE -> goc
     * ============================================================ */
    float a[2];
    for (uint8_t k = 0U; k < 2U; k++)
    {
        const float e = h->v_sp[k] - h->v[k];
        h->i_v[k] = clampf(h->i_v[k] + POS_VEL_KI * e * dt, -POS_VEL_I_MAX, POS_VEL_I_MAX);
        a[k] = POS_VEL_KP * e + h->i_v[k];
    }
    const float amag = sqrtf(a[0] * a[0] + a[1] * a[1]);
    if (amag > POS_ACC_MAX)
    {
        a[0] *= POS_ACC_MAX / amag;
        a[1] *= POS_ACC_MAX / amag;
    }
    h->a_cmd[0] = a[0];
    h->a_cmd[1] = a[1];

    const float yaw = sys->att_src.ins[2];
    const float cy = cosf(yaw);
    const float sy = sinf(yaw);
    const float a_fwd = cy * a[0] + sy * a[1];
    const float a_right = -sy * a[0] + cy * a[1];
    float roll = atanf(a_right / g);
    float pitch = -atanf(a_fwd / g);
    roll = clampf(roll, -POS_TILT_MAX_RAD, POS_TILT_MAX_RAD);
    pitch = clampf(pitch, -POS_TILT_MAX_RAD, POS_TILT_MAX_RAD);

    if (h->blend < 1.0f)
    {
        h->blend += dt / POS_ENGAGE_BLEND_S;
        if (h->blend > 1.0f)
            h->blend = 1.0f;
        roll = h->roll_rel + h->blend * (roll - h->roll_rel);
        pitch = h->pitch_rel + h->blend * (pitch - h->pitch_rel);
    }
    sig->angle_sp.roll = roll;
    sig->angle_sp.pitch = pitch;
    h->roll = roll;
    h->pitch = pitch;
}
