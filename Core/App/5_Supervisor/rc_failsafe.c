#include "5_Supervisor/rc_failsafe.h"
#include "5_Supervisor/fault_report.h"
#include "5_Supervisor/flight_mode.h"
#include "5_Supervisor/ground_detector.h"
#include "Receiver/receiver.h"
#include "flight_system.h"
#include "main.h"
#include <math.h>

/* ============================================================
 *                           STATE
 * ============================================================ */
static uint8_t  fs_active = 0U;
static uint8_t  fs_src = 0U;
static uint8_t  fs_descending = 0U;
static uint8_t  fs_sig_frames = 0U;
static uint8_t  fs_ok_frames = 0U;
static uint32_t fs_last_frame_ms = 0U;
static uint32_t fs_start_ms = 0U;
static uint32_t fs_still_ms = 0U;
static float    fs_noalt_thrust = 0.0f;

/* ============================================================
 *                          HELPERS
 * ============================================================ */
static uint8_t fs_armed(void)
{
    const SystemMode_t m = FlightMode_Get();
    return (uint8_t)((m == SYSTEM_MODE_IDLE) || (m == SYSTEM_MODE_FLIGHT));
}

static void fs_hold_level(ControlSystem_t *sys)
{
    ControlSignals_t *s = &sys->signals;
    s->roll_manual = 0.0f;
    s->pitch_manual = 0.0f;
    if (s->pos_hold_active == 0U)
    {
        s->angle_sp.roll = 0.0f;
        s->angle_sp.pitch = 0.0f;
    }
    s->rate_sp.r = 0.0f;
    s->throttle_stick = 0.5f;
    s->thrust_manual = fs_noalt_thrust;
    if (s->alt_hold_active == 0U)
        s->thrust_sp = fs_noalt_thrust;
}

static void fs_cut(uint32_t detail)
{
    Fault_Report(FAULT_RC_FAILSAFE, DRV_ERR_TIMEOUT, detail | fs_src);
    fs_descending = 0U;
    FlightMode_ForceSafety(1U);
}

static void fs_activate(ControlSystem_t *sys, uint8_t src, uint32_t now_ms)
{
    if (fs_active != 0U)
    {
        fs_src |= src;
        return;
    }
    fs_active = 1U;
    fs_src = src;
    fs_start_ms = now_ms;
    fs_still_ms = now_ms;
    Fault_Report(FAULT_RC_FAILSAFE, DRV_ERR_STALE, ((uint32_t)FlightMode_Get() << 8) | src);

    if (fs_armed() == 0U)
        return;
    if (GroundDetector_IsOnGround() != 0U)
    {
        fs_cut(RC_FS_DET_ON_GROUND);
        return;
    }
    const float hover = FlightParams_HoverThrust(sys);
    const float t = (sys->signals.thrust_sp < hover) ? sys->signals.thrust_sp : hover;
    fs_noalt_thrust = RC_FS_NOALT_THRUST_RATIO * t;
    fs_descending = 1U;
    fs_hold_level(sys);
}

/* ============================================================
 *                     RECEIVER FRAME HOOK
 * ============================================================ */
uint8_t RcFailsafe_OnFrame(ControlSystem_t *sys)
{
    const uint32_t now = HAL_GetTick();
    const uint16_t raw = sys->sensor.ibus.raw_us[RC_FS_CHANNEL];
    fs_last_frame_ms = now;

    if (raw < RC_FS_RAW_LOW_US)
    {
        fs_ok_frames = 0U;
        if (fs_sig_frames < 0xFFU)
            fs_sig_frames++;
        if (fs_sig_frames >= RC_FS_CONFIRM_FRAMES)
            fs_activate(sys, RC_FS_SRC_SIGNAL, now);
        return 1U;
    }
    if (raw >= RC_FS_RAW_CLEAR_US)
    {
        fs_sig_frames = 0U;
        if (fs_ok_frames < 0xFFU)
            fs_ok_frames++;
    }

    if (fs_active == 0U)
        return 0U;
    if (fs_ok_frames < RC_FS_CONFIRM_FRAMES)
        return 1U;
    if (fs_descending != 0U)
    {
        const SystemMode_t req = Receiver_DecodeMode(&sys->sensor.ibus);
        if ((req != SYSTEM_MODE_SAFETY) && (req != SYSTEM_MODE_SAFETY1))
            return 1U;
    }
    fs_active = 0U;
    fs_src = 0U;
    fs_descending = 0U;
    return 0U;
}

/* ============================================================
 *                     PERIODIC UPDATE
 * ============================================================ */
void RcFailsafe_Update(ControlSystem_t *sys, uint32_t now_ms)
{
    if ((now_ms - fs_last_frame_ms) > RC_FS_NOFRAME_MS)
    {
        fs_ok_frames = 0U;
        fs_activate(sys, RC_FS_SRC_NOFRAME, now_ms);
    }

    if ((fs_active == 0U) || (fs_descending == 0U))
        return;
    if (fs_armed() == 0U)
    {
        fs_descending = 0U;
        return;
    }

    fs_hold_level(sys);

    const AltSrc_t *e = &sys->alt_src;
    const float hover = FlightParams_HoverThrust(sys);
    const uint8_t still = (uint8_t)((e->valid != 0U) && (fabsf(e->v) < RC_FS_LANDED_V_MS) &&
                                    (e->h < RC_FS_LANDED_H_M) &&
                                    (sys->signals.thrust_sp <= RC_FS_LANDED_THRUST_RATIO * hover));
    if (still == 0U)
        fs_still_ms = now_ms;
    else if ((now_ms - fs_still_ms) >= RC_FS_LANDED_MS)
    {
        fs_cut(RC_FS_DET_LANDED);
        return;
    }

    if ((now_ms - fs_start_ms) >= RC_FS_MAX_MS)
        fs_cut(RC_FS_DET_TIMEOUT);
}

/* ============================================================
 *                          QUERY
 * ============================================================ */
uint8_t RcFailsafe_Active(void)
{
    return fs_active;
}

uint8_t RcFailsafe_Source(void)
{
    return fs_src;
}

uint8_t RcFailsafe_Descending(void)
{
    return fs_descending;
}
