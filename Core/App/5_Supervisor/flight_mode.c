/* =====================================================================
 * flight_mode.c - che do bay va dieu kien ARM
 *   Tan so  : moi frame iBUS (doi che do); doc o moi vong
 *   Vao     : CH4/CH5 tay cam, pin, offset accel, PID tu PC
 *   Ra      : mode, cfg (vong nao duoc chay)
 *   Goi boi : task_table.c, main.c, rf24.c, fault_watchdog.c
 * ===================================================================== */
#include "5_Supervisor/flight_mode.h"
#include "flight_system.h"
#include "PWM/PWM.h"
#include "RF24/rf24.h"

/* mode table moved from header to C file to avoid multiple-definition
   and circular-include problems. */
const ModeConfig_t mode_table[] = {
    [SYSTEM_MODE_SAFETY] = {
        .enable_rate = 0,
        .enable_angle = 0,
        .enable_velocity = 0,
        .enable_position = 0,
        .enable_motor_output = 0
    },
    [SYSTEM_MODE_FLIGHT] = {
        .enable_rate = 1,
        .enable_angle = 1,
        .enable_velocity = 1,
        .enable_position = 1,
        .enable_motor_output = 1
    },
    [SYSTEM_MODE_IDLE] = {
        .enable_rate = 1,
        .enable_angle = 1,
        .enable_velocity = 0,
        .enable_position = 0,
        .enable_motor_output = 1
    },
    [SYSTEM_MODE_TEST] = {
        .enable_rate = 0,
        .enable_angle = 0,
        .enable_velocity = 0,
        .enable_position = 0,
        .enable_motor_output = 1
    }
};

static SystemMode_t mode = SYSTEM_MODE_SAFETY;
static const ModeConfig_t *cfg = &mode_table[SYSTEM_MODE_SAFETY];
/* = 1 khi khoi dong: bat buoc gat cong tac ve SAFETY truoc khi cho phep motor chay */
static uint8_t safety_rearm_required = 1U;
static uint8_t safety_rearm_allowed = 1U;

SystemMode_t Scheduler_GetMode(void)
{
    return mode;
}

const ModeConfig_t *FlightMode_GetConfig(void)
{
    return cfg;
}

uint8_t FlightMode_PidEnabled(const ControlSystem_t *sys)
{
    return (uint8_t)((mode != SYSTEM_MODE_TEST) &&
                     (cfg->enable_rate != 0U) &&
                     (sys->signals.thrust_sp >= Scheduler_GetFlightTuning()->pid_enable_ratio * FlightParams_HoverThrust(sys)));
}

void Scheduler_ForceSafetyMode(uint8_t allow_rearm)
{
    PWM_MotorTest_Stop();
    mode = SYSTEM_MODE_SAFETY;
    cfg = &mode_table[SYSTEM_MODE_SAFETY];
    safety_rearm_required = 1U;
    safety_rearm_allowed = allow_rearm;
    TaskTable_ResetPipeline();   /* pid_active_last_tick, gyro_read_tick, gyro_pipeline_count = 0 */
}

void FlightMode_HandleRequest(ControlSystem_t *sys, SystemMode_t requested_mode)
{
    if (requested_mode <= SYSTEM_MODE_RESERVED)
        requested_mode = SYSTEM_MODE_SAFETY;
    /* Chua nhan offset accel tu PC (khoi dong / reset sensor): cam bay */
    if ((requested_mode == SYSTEM_MODE_FLIGHT) && (AccelOffset_IsValid() == 0U))
        requested_mode = SYSTEM_MODE_SAFETY;
    /* Chua nhan PID Rate+Angle tu PC tu khi khoi dong (vd vua cam lai STM32):
     * PID mac dinh firmware = 0 -> cam VAO IDLE / FLIGHT tu BAT KY mode nao
     * (truoc chi chan tu SAFETY nen gat cong tac qua TEST roi sang IDLE van lot).
     * Dang o IDLE / FLIGHT roi thi khong cat (khong xay ra vi co chi mat khi MCU
     * reset, luc do mode da ve SAFETY). TEST (thu motor) van cho phep. */
    if ((NRF24_IsRateAnglePidReceived() == 0U) &&
        ((requested_mode == SYSTEM_MODE_IDLE) || (requested_mode == SYSTEM_MODE_FLIGHT)) &&
        (mode != SYSTEM_MODE_IDLE) && (mode != SYSTEM_MODE_FLIGHT))
        requested_mode = SYSTEM_MODE_SAFETY;
    /* Pin yeu: khong cho ARM bat ky mode nao tu SAFETY. Da ARM roi thi
     * khong cat giua chung (tranh roi khi sut ap luc tai nang). */
    if ((Scheduler_IsVbatLow() != 0U) && (mode == SYSTEM_MODE_SAFETY))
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

    if (mode != previous_mode)
    {
        Rate_PID_Reset(&sys->rate_ctrl);
        Angle_PID_Reset(&sys->angle_ctrl);
        Torque_PID_Reset(&sys->signals.torque_pid);
        sys->signals.rate_sp.p = 0.0f;
        sys->signals.rate_sp.q = 0.0f;
        sys->signals.rate_sp.r = 0.0f;
    }

    /* Test motor chi hop le trong TEST: gat cong tac ra la tat ngay */
    if (mode != SYSTEM_MODE_TEST)
        PWM_MotorTest_Stop();

    cfg = &mode_table[mode];
}
