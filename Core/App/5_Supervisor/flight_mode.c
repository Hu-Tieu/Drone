/* ============================================================
 *        flight_mode.c - che do bay va dieu kien ARM
 * ============================================================ */
#include "5_Supervisor/flight_mode.h"
#include "flight_system.h"
#include "PWM/PWM.h"
#include "RF24/rf24.h"
#include "5_Supervisor/debug_mode.h"
#include "5_Supervisor/arm_check.h"
#include "Receiver/receiver.h"

const ModeConfig_t mode_table[] = {
    [SYSTEM_MODE_SAFETY] = {
        .enable_rate = 0,
        .enable_angle = 0,
        .enable_velocity = 0,
        .enable_position = 0
    },
    [SYSTEM_MODE_FLIGHT] = {
        .enable_rate = 1,
        .enable_angle = 1,
        .enable_velocity = 1,
        .enable_position = 1
    },
    [SYSTEM_MODE_IDLE] = {
        .enable_rate = 1,
        .enable_angle = 1,
        .enable_velocity = 0,
        .enable_position = 0
    },
    [SYSTEM_MODE_TEST] = {
        .enable_rate = 0,
        .enable_angle = 0,
        .enable_velocity = 0,
        .enable_position = 0
    },
    [SYSTEM_MODE_DEBUG] = {
        .enable_rate = 0,
        .enable_angle = 0,
        .enable_velocity = 0,
        .enable_position = 0
    }
};

static SystemMode_t mode = SYSTEM_MODE_SAFETY;
static const ModeConfig_t *cfg = &mode_table[SYSTEM_MODE_SAFETY];
static uint8_t safety_rearm_required = 1U;
static uint8_t safety_rearm_allowed = 1U;

SystemMode_t FlightMode_Get(void)
{
    return mode;
}

const ModeConfig_t *FlightMode_GetConfig(void)
{
    return cfg;
}

uint8_t FlightMode_RearmPending(void)
{
    return safety_rearm_required;
}

static uint8_t is_armed(SystemMode_t m)
{
    return (uint8_t)((m == SYSTEM_MODE_IDLE) || (m == SYSTEM_MODE_FLIGHT));
}

uint8_t FlightMode_PidEnabled(const ControlSystem_t *sys)
{
    return (uint8_t)((mode != SYSTEM_MODE_TEST) && (mode != SYSTEM_MODE_DEBUG) &&
                     (cfg->enable_rate != 0U) &&
                     (sys->signals.thrust_sp >= FlightParams_Get()->pid_enable_ratio * FlightParams_HoverThrust(sys)));
}

void FlightMode_ForceSafety(uint8_t allow_rearm)
{
    PWM_MotorTest_Stop();
    DebugMode_Stop();
    mode = SYSTEM_MODE_SAFETY;
    cfg = &mode_table[SYSTEM_MODE_SAFETY];
    safety_rearm_required = 1U;
    safety_rearm_allowed = allow_rearm;
    TaskTable_ResetPipeline();
}

void FlightMode_HandleRequest(ControlSystem_t *sys, SystemMode_t requested_mode)
{
    if (requested_mode == SYSTEM_MODE_SAFETY1)
        requested_mode = SYSTEM_MODE_SAFETY;
    if ((is_armed(mode) != 0U) &&
        ((requested_mode == SYSTEM_MODE_DEBUG) || (requested_mode == SYSTEM_MODE_TEST)))
        requested_mode = mode;
    if ((is_armed(requested_mode) != 0U) && (is_armed(mode) == 0U) &&
        (sys->sensor.ibus.raw_us[RC_CH_THROTTLE] > ARM_THR_MAX_US))
    {
        requested_mode = SYSTEM_MODE_SAFETY;
        if (safety_rearm_required == 0U)
        {
            safety_rearm_required = 1U;
            safety_rearm_allowed = 1U;
        }
    }
    if ((requested_mode == SYSTEM_MODE_FLIGHT) && (AccelOffset_IsValid() == 0U))
        requested_mode = SYSTEM_MODE_SAFETY;
    if ((is_armed(requested_mode) != 0U) && (is_armed(mode) == 0U) &&
        ((ArmCheck_Mask() & (uint8_t)~ARM_BLK_REARM) != 0U))
        requested_mode = SYSTEM_MODE_SAFETY;
    if ((BatteryMonitor_IsLow() != 0U) && (mode == SYSTEM_MODE_SAFETY))
        requested_mode = SYSTEM_MODE_SAFETY;

    SystemMode_t previous_mode = mode;
    if (safety_rearm_required != 0U)
    {
        if ((safety_rearm_allowed != 0U) &&
            (requested_mode == SYSTEM_MODE_SAFETY))
            safety_rearm_required = 0U;
        mode = SYSTEM_MODE_SAFETY;
    }
    else
    {
        mode = requested_mode;
    }

    if (((is_armed(mode) != 0U) && (is_armed(previous_mode) == 0U)) ||
        (mode == SYSTEM_MODE_DEBUG) || (mode == SYSTEM_MODE_TEST))
        ArmCheck_Consume();

    if (mode != previous_mode)
    {
        RateCtrl_Reset(&sys->rate_ctrl);
        AngleCtrl_Reset(&sys->angle_ctrl);
        RateCtrl_ResetTorque(&sys->signals.torque_pid);
        sys->signals.rate_sp.p = 0.0f;
        sys->signals.rate_sp.q = 0.0f;
        sys->signals.rate_sp.r = 0.0f;
    }

    if ((mode == SYSTEM_MODE_TEST) || (mode == SYSTEM_MODE_IDLE) || (mode == SYSTEM_MODE_FLIGHT))
        Prefilter_SetBypass(0U);
    if (mode != SYSTEM_MODE_TEST)
        PWM_MotorTest_Stop();
    if ((mode != SYSTEM_MODE_DEBUG) || (previous_mode != SYSTEM_MODE_DEBUG))
        DebugMode_Stop();

    cfg = &mode_table[mode];
}
