/* ============================================================
 *        arm_check.c - dieu kien ARM + giay phep tu PC
 * ============================================================ */
#include "5_Supervisor/arm_check.h"
#include "5_Supervisor/fault_report.h"
#include "5_Supervisor/flight_mode.h"
#include "5_Supervisor/battery_monitor.h"
#include "flight_system.h"
#include "RF24/rf24.h"

/* ============================================================
 *                           STATE
 * ============================================================ */
static uint8_t  arm_mask = ARM_BLK_NO_PERMIT | ARM_BLK_REARM;
static uint8_t  permit = 0U;
static uint8_t  stall_cut = 0U;
static uint16_t baro_seq = 0U;
static uint32_t baro_ms = 0U;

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

    if (sys->sensor.baro.seq != baro_seq)
    {
        baro_seq = sys->sensor.baro.seq;
        baro_ms = now_ms;
    }
    if ((baro_ms == 0U) || ((now_ms - baro_ms) > ARM_BARO_STALE_MS))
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
    if (stall_cut != 0U)
        m |= ARM_BLK_IMU_STALL_CUT;

    if ((latched & (1UL << FAULT_ADC)) != 0U)
        m |= ARM_BLK_ADC;

    if ((fault_recent(FAULT_IMU_DROP, now_ms) != 0U) ||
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
