/* ============================================================
 *     ground_detector.c - phat hien o dat / da cat canh
 * ============================================================ */
#include "5_Supervisor/ground_detector.h"
#include "flight_system.h"

static uint8_t on_ground = 1U;
static uint16_t airborne_ticks = 0U;

uint8_t Scheduler_IsOnGround(void)
{
    return on_ground;
}

void GroundDetector_Update(const ControlSystem_t *sys, uint8_t pid_active)
{
    const uint16_t confirm_ticks =
        (uint16_t)(((uint32_t)Scheduler_GetFlightTuning()->airborne_confirm_ms * GYRO_UPDATE_HZ) / 1000U);
    const float ground_ratio = (on_ground != 0U) ? Scheduler_GetFlightTuning()->landed_ratio
                                                 : Scheduler_GetFlightTuning()->ground_return_ratio;

    if ((pid_active == 0U) ||
        (sys->signals.thrust_sp < ground_ratio * FlightParams_HoverThrust(sys)))
    {
        on_ground = 1U;
        airborne_ticks = 0U;
        return;
    }

    if ((on_ground != 0U) && (++airborne_ticks >= confirm_ticks))
        on_ground = 0U;
}

void GroundDetector_FreezeIntegrators(ControlSystem_t *sys)
{
    sys->rate_ctrl.p.integrator = 0.0f;
    sys->rate_ctrl.q.integrator = 0.0f;
    sys->rate_ctrl.r.integrator = 0.0f;
    sys->angle_ctrl.roll.integrator = 0.0f;
    sys->angle_ctrl.pitch.integrator = 0.0f;
    sys->angle_ctrl.yaw.integrator = 0.0f;
}
