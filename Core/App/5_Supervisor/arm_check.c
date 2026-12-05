/* ============================================================
 *        arm_check.c - dieu kien ARM + giay phep tu PC
 * ============================================================ */
#include "5_Supervisor/arm_check.h"
#include "5_Supervisor/fault_report.h"
#include "5_Supervisor/flight_mode.h"
#include "5_Supervisor/battery_monitor.h"
#include "5_Supervisor/health.h"
#include "flight_system.h"
#include "1_Estimation/ins_ekf/ins_app.h"
#include "RF24/rf24.h"
#include "Receiver/receiver.h"

/* ============================================================
 *                           STATE
 * ============================================================ */
static uint8_t  arm_mask = ARM_BLK_NO_PERMIT | ARM_BLK_REARM;
static uint8_t  permit = 0U;
static uint8_t  stall_cut = 0U;

/* ============================================================
 *                          HELPERS
 * ============================================================ */
static uint8_t fault_recent(FaultSrc_t src, uint32_t now_ms)
{
    FaultEntry_t f;
    if ((Fault_Snapshot(src, &f) == 0U) || (f.count == 0U))
        return 0U;
    return (uint8_t)((now_ms - f.last_ms) < ARM_IMU_RECENT_MS);
}

/* ============================================================
 *                          UPDATE
 * ============================================================ */
void ArmCheck_Update(const ControlSystem_t *sys, uint32_t now_ms)
{
    const uint32_t latched = Fault_Latched();
    uint8_t m = 0U;

    const uint8_t h = Health_Get();
    if ((h & HLT_BARO) == 0U)
        m |= ARM_BLK_BARO_STALE;

    if ((latched & (1UL << FAULT_IMU_STALL)) == 0U)
        stall_cut = 0U;
    else
    {
        FaultEntry_t f;
        if ((Fault_Snapshot(FAULT_IMU_STALL, &f) != 0U) &&
            ((f.last_detail & FAULT_DET_IMU_STALL_CUT) != 0U))
            stall_cut = 1U;
    }
    if ((stall_cut != 0U) || ((latched & (1UL << FAULT_ADC)) != 0U))
        m |= ARM_BLK_FAULT;

    if ((Receiver_Switches()->swc == RC_SWC_GPS_HOLD) && ((h & HLT_GPS) == 0U))
        m |= ARM_BLK_NAV_GPS;

    if (((h & HLT_IMU) == 0U) ||
        (fault_recent(FAULT_IMU_DROP, now_ms) != 0U) ||
        (fault_recent(FAULT_LOOP_OVERRUN, now_ms) != 0U))
        m |= ARM_BLK_IMU_RECENT;

    if (BatteryMonitor_IsLow() != 0U)
        m |= ARM_BLK_VBAT_LOW;

    if (NRF24_IsRateAnglePidReceived() == 0U)
        m |= ARM_BLK_SETUP;

    if (FlightMode_RearmPending() != 0U)
        m |= ARM_BLK_REARM;

    if ((m & ARM_BLK_PERMIT_MASK) != 0U)
        permit = 0U;
    if (permit == 0U)
        m |= ARM_BLK_NO_PERMIT;

    arm_mask = m;
}

/* ============================================================
 *                       PERMIT / QUERY
 * ============================================================ */
uint8_t ArmCheck_Mask(void)
{
    return arm_mask;
}

uint8_t ArmCheck_Grant(void)
{
    if ((FlightMode_Get() != SYSTEM_MODE_SAFETY) || ((arm_mask & ARM_BLK_PERMIT_MASK) != 0U))
        return 0U;
    permit = 1U;
    arm_mask &= (uint8_t)~ARM_BLK_NO_PERMIT;
    return 1U;
}

void ArmCheck_Consume(void)
{
    permit = 0U;
    arm_mask |= ARM_BLK_NO_PERMIT;
}
