/* =====================================================================
 * altitude_hold.c - vong giu do cao (P vi tri + PI van toc)
 *   Tan so  : 100 Hz (VELOCITY_LOOP_HZ)
 *   Vao     : sys->alt_est (h, v), signals.throttle_stick, thrust_manual
 *   Ra      : signals.thrust_sp (khi dang giu), alt_hold_active
 *   Goi boi : 6_Runtime/task_table.c -> gyro_process_sample
 * ===================================================================== */
#include "3_Control/altitude_hold.h"
#include "flight_system.h"
#include "Lib/math_utils.h"

/* =========================================================
 *                ALTITUDE HOLD
 *  z_sp --P--> vz_sp (+ feedforward can ga) --PI--> a_cmd
 *  thrust = hover_thrust * (1 + a_cmd / g)
 *  Can ga: giua (+-deadband) = giu, len/xuong = toc do leo/ha.
 * ========================================================= */
/* Tra quyen ve ga tay ngay */
static void alt_hold_release_now(ControlSystem_t *sys)
{
    sys->alt_hold.releasing = 0U;
    sys->signals.alt_hold_active = 0U;
    sys->signals.thrust_sp = sys->signals.thrust_manual;
}

static void alt_hold_disengage(ControlSystem_t *sys, uint8_t ramp)
{
    AltHold_t *ah = &sys->alt_hold;
    ah->engaged = 0U;
    sys->signals.velocity_sp.vz = 0.0f;
    PID_Reset(&sys->position_ctrl.z);
    PID_Reset(&sys->velocity_ctrl.vz);

    if (ramp != 0U)
    {
        /* Giu alt_hold_active = 1 de Receiver_Mapping khong ghi de thrust_sp;
         * AltHold_Update chuyen muot ve ga tay trong ALT_RELEASE_S */
        ah->releasing = 1U;
        ah->release_t = 0.0f;
        ah->thrust_release = sys->signals.thrust_sp;
        return;
    }
    alt_hold_release_now(sys);
}

void AltHold_Update(ControlSystem_t *sys, uint8_t allow, uint8_t airborne)
{
    AltHold_t *ah = &sys->alt_hold;
    AltitudeEstimator_t *e = &sys->alt_est;
    ControlSignals_t *sig = &sys->signals;

    const float dt = dt_or_nominal(sys->state.dt_velocity, 1.0f / (float)VELOCITY_LOOP_HZ);
    const float g = (sys->sensor.imu.g_est > 0.1f) ? sys->sensor.imu.g_est : GRAVITY;
    const float mg = DRONE_MASS * g;
    const float stick = sig->throttle_stick;
    const uint8_t stick_cut = (uint8_t)(stick <= ALT_STICK_CUT);

    uint8_t want = (uint8_t)((allow != 0U) && (e->valid != 0U) && (stick_cut == 0U));
    /* Chi BAT khi da cao hon ALT_ENGAGE_MIN_H_M (cat canh bang ga tay o FLIGHT);
     * da giu roi thi ha thap hon van giu (ha canh bang can ga) */
    if ((ah->engaged == 0U) && (e->h < ALT_ENGAGE_MIN_H_M))
        want = 0U;

    if (want == 0U)
    {
        if (ah->engaged != 0U)
            alt_hold_disengage(sys, (uint8_t)((airborne != 0U) && (stick_cut == 0U)));

        if (ah->releasing != 0U)
        {
            if ((airborne == 0U) || (stick_cut != 0U))
            {
                alt_hold_release_now(sys);   /* cham dat / SAFETY / keo ga sat day */
            }
            else
            {
                ah->release_t += dt;
                const float f = ah->release_t / ALT_RELEASE_S;
                if (f >= 1.0f)
                    alt_hold_release_now(sys);
                else
                    sig->thrust_sp = ah->thrust_release +
                                     f * (sig->thrust_manual - ah->thrust_release);
            }
        }
        return;
    }

    /* Dang chuyen ve ga tay ma lai du dieu kien: vao lai, tron tu thrust hien tai */
    ah->releasing = 0U;

    /* ---- Vao giu do cao ----
     * Luc day hover = m*g (KF da hieu chinh) thay vi luc day ga tay luc gat:
     * khong phu thuoc tay ga dang o dau. Chuyen muot tu ga tay trong ALT_ENGAGE_BLEND_S.
     * Setpoint dat truoc theo van toc de ham lai neu drone dang len / xuong. */
    if (ah->engaged == 0U)
    {
        ah->engaged = 1U;
        ah->stick_center = clampf(stick, ALT_STICK_CENTER_MIN, ALT_STICK_CENTER_MAX);
        sig->alt_hold_active = 1U;
        sig->position_sp.z = e->h + clampf(e->v * ALT_ENGAGE_LEAD_S,
                                           -ALT_ENGAGE_LEAD_MAX_M, ALT_ENGAGE_LEAD_MAX_M);
        e->reset_delta = 0.0f;
        ah->hover_thrust = mg;
        ah->thrust_engage = sig->thrust_sp;
        ah->blend = 0.0f;
        PID_Reset(&sys->position_ctrl.z);
        PID_Reset(&sys->velocity_ctrl.vz);
    }

    /* ---- Doi dia hinh: dich setpoint cung luong voi estimator ---- */
    sig->position_sp.z += e->reset_delta;
    e->reset_delta = 0.0f;

    /* ---- Can ga -> toc do leo/ha ---- */
    /* "Giua" = vi tri can ga luc vao giu do cao (chot o engage), khong phai 0.5 co
     * dinh: can de yen o muc hover ga tay (~0.39) -> giu, khong tut dan */
    const float center = ah->stick_center;
    const float s = stick - center;
    float vz_stick = 0.0f;
    if (s > ALT_STICK_DEADBAND)
        vz_stick = (s - ALT_STICK_DEADBAND) /
                   ((1.0f - center) - ALT_STICK_DEADBAND) * ALT_CLIMB_RATE_MAX;
    else if (s < -ALT_STICK_DEADBAND)
        vz_stick = (s + ALT_STICK_DEADBAND) /
                   (center - ALT_STICK_DEADBAND) * ALT_DESCEND_RATE_MAX;

    /* Setpoint chay theo can ga, bi "xich" quanh h de khong tich luy */
    sig->position_sp.z += vz_stick * dt;
    sig->position_sp.z = clampf(sig->position_sp.z,
                                e->h - ALT_SP_LEASH_M, e->h + ALT_SP_LEASH_M);

    /* ---- Vong do cao (P) + feedforward ---- */
    float vz_sp = PID_Update(&sys->position_ctrl.z, sig->position_sp.z, e->h, dt, 0U)
                  + vz_stick;
    vz_sp = clampf(vz_sp, -ALT_VZ_MAX, ALT_VZ_MAX);
    sig->velocity_sp.vz = vz_sp;

    /* ---- Vong van toc (PI) -> gia toc -> luc day ---- */
    const float a_cmd = PID_Update(&sys->velocity_ctrl.vz, vz_sp, e->v, dt, 0U);

    float thrust = ah->hover_thrust * (1.0f + a_cmd / g);
    thrust = clampf(thrust, ALT_THRUST_MIN_RATIO * mg, ALT_THRUST_MAX_RATIO * mg);
    if (ah->blend < 1.0f)
    {
        ah->blend += dt / ALT_ENGAGE_BLEND_S;
        if (ah->blend > 1.0f)
            ah->blend = 1.0f;
        thrust = ah->thrust_engage + ah->blend * (thrust - ah->thrust_engage);
    }
    sig->thrust_sp = thrust;
}
