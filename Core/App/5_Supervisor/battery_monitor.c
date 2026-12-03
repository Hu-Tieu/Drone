/* ============================================================
 *     battery_monitor.c - co pin yeu (cam ARM), loi ADC
 * ============================================================ */
#include "5_Supervisor/battery_monitor.h"
#include "5_Supervisor/fault_report.h"
#include "Battery/battery.h"
#include "main.h"

static uint8_t  vbat_low = 1U;
static uint8_t  stale_reported = 0U;
static uint32_t last_sample_ms = 0U;
static uint32_t last_restart_ms = 0U;

uint8_t BatteryMonitor_IsLow(void)
{
    return vbat_low;
}

static void update_low(float vbat)
{
    if (vbat < VBAT_ARM_MIN)
        vbat_low = 1U;
    else if (vbat > (VBAT_ARM_MIN + VBAT_ARM_HYST))
        vbat_low = 0U;
}

/* ============================================================
 *                       MAU ADC MOI
 * ============================================================ */
void BatteryMonitor_OnSample(float *vbat, uint8_t channel)
{
    float v = 0.0f;
    uint32_t detail = 0U;

    last_sample_ms = HAL_GetTick();
    stale_reported = 0U;

    const DrvStatus_t st = Battery_Read(&v, channel, &detail);
    if (st != DRV_OK)
    {
        Fault_Report(FAULT_ADC, st, detail);
        return;
    }
    if ((Fault_Latched() & (1UL << FAULT_ADC)) != 0U)
        return;

    *vbat = v;
    update_low(v);
}

/* ============================================================
 *                 ADC DUNG -> BAO + KHOI DONG LAI
 * ============================================================ */
void BatteryMonitor_Service(uint32_t now_ms, uint8_t at_safety)
{
    const uint32_t age = now_ms - last_sample_ms;
    if (age <= VBAT_STALE_MS)
        return;

    if (stale_reported == 0U)
    {
        stale_reported = 1U;
        Fault_Report(FAULT_ADC, DRV_ERR_STALE, age);
    }

    if ((at_safety != 0U) && ((now_ms - last_restart_ms) >= VBAT_RESTART_MS))
    {
        last_restart_ms = now_ms;
        (void)Fault_Hal(FAULT_ADC, Battery_Reinit(), 0U);
    }
}
