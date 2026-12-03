/* ============================================================
 *            fault_watchdog.c - watchdog mau IMU
 * ============================================================ */
#include "5_Supervisor/fault_watchdog.h"
#include "5_Supervisor/fault_report.h"
#include "5_Supervisor/health.h"
#include "flight_system.h"
#include "RF24/rf24.h"
#include "main.h"

/* ============================================================
 *                      Watchdog mau IMU
 * ============================================================ */
#define IMU_STALL_RECOVER_MS   15U
#define IMU_STALL_CUT_MS       100U
#define IMU_RECOVER_RETRY_MS   50U
#define IMU_STALL_TELEM_MS     20U
#define IMU_RESTART_RETRY_MS   1000U
#define BARO_RESTART_STALE_MS  1000U
#define BARO_RESTART_MAX_SHIFT 5U

static uint32_t last_restart_ms = 0U;
static uint32_t baro_bad_ms = 0U;
static uint8_t  baro_tries = 0U;

/* ============================================================
 *          Khoi dong lai cam bien (chi o SAFETY)
 * ============================================================ */
static void sensors_restart(uint32_t now, uint8_t which)
{
    last_restart_ms = now;
    const DrvStatus_t st = IMU_RestartSensors(which);
    Fault_Report(FAULT_IMU_INIT, st, FAULT_DET_IMU_RESTART | which);
}

static void baro_service(uint32_t now)
{
    if ((Health_Get() & HLT_BARO) != 0U)
        baro_tries = 0U;
    if ((FlightMode_Get() != SYSTEM_MODE_SAFETY) || ((Health_Get() & HLT_BARO) != 0U))
    {
        baro_bad_ms = 0U;
        return;
    }
    if (baro_bad_ms == 0U)
        baro_bad_ms = now;
    const uint8_t shift = (baro_tries < BARO_RESTART_MAX_SHIFT) ? baro_tries : BARO_RESTART_MAX_SHIFT;
    if ((now - baro_bad_ms) >= (BARO_RESTART_STALE_MS << shift))
    {
        baro_bad_ms = 0U;
        if (baro_tries < 0xFFU)
            baro_tries++;
        sensors_restart(now, IMU_RESTART_BMP388);
    }
}

static void imu_stall_cut_motors(ControlSystem_t *sys)
{
    FlightMode_ForceSafety(1U);
    MotorOutput_SetZero(&sys->signals.u_esc);
    MotorOutput_Write(&sys->signals.u_esc);
    sys->signals.thrust_sp = 0.0f;
}

void FaultWatchdog_Update(SchedulerContext_t *ctx)
{
    static uint8_t stalled = 0U;
    static uint8_t motors_cut = 0U;
    static uint32_t last_recover_ms = 0U;
    static uint32_t last_telem_ms = 0U;
    ControlSystem_t *sys = (ControlSystem_t *)ctx->sys;
    const uint32_t age = IMU_MsSinceLastSample();
    const uint32_t now = HAL_GetTick();

    if (age < IMU_STALL_RECOVER_MS)
    {
        stalled = 0U;
        motors_cut = 0U;
        baro_service(now);
        return;
    }

    if (stalled == 0U)
    {
        stalled = 1U;
        last_recover_ms = now - IMU_RECOVER_RETRY_MS;
        Fault_Report(FAULT_IMU_STALL, DRV_ERR_STALE, age);
    }

    if ((now - last_recover_ms) >= IMU_RECOVER_RETRY_MS)
    {
        last_recover_ms = now;
        const DrvStatus_t rec = IMU_BusRecover();
        if (rec != DRV_OK)
            Fault_Report(FAULT_IMU_STALL, rec, age);
        if ((rec != DRV_OK) && (motors_cut == 0U))
        {
            motors_cut = 1U;
            Fault_Report(FAULT_IMU_STALL, rec, FAULT_DET_IMU_STALL_CUT | age);
            imu_stall_cut_motors(sys);
        }
    }

    if ((motors_cut == 0U) && (IMU_MsSinceLastSample() >= IMU_STALL_CUT_MS))
    {
        motors_cut = 1U;
        Fault_Report(FAULT_IMU_STALL, DRV_ERR_TIMEOUT, FAULT_DET_IMU_STALL_CUT | IMU_MsSinceLastSample());
        imu_stall_cut_motors(sys);
    }

    if ((FlightMode_Get() == SYSTEM_MODE_SAFETY) &&
        (IMU_MsSinceLastSample() >= IMU_STALL_CUT_MS) &&
        ((now - last_restart_ms) >= IMU_RESTART_RETRY_MS))
        sensors_restart(now, IMU_RESTART_BMX160 | IMU_RESTART_BMP388);

    if (motors_cut != 0U)
    {
        MotorOutput_SetZero(&sys->signals.u_esc);
        MotorOutput_Write(&sys->signals.u_esc);
        if ((now - last_telem_ms) >= IMU_STALL_TELEM_MS)
        {
            last_telem_ms = now;
            (void)NRF24_Send();
        }
    }
}
