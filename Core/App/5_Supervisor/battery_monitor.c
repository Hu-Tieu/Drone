/* ============================================================
 *          battery_monitor.c - co pin yeu (cam ARM)
 * ============================================================ */
#include "5_Supervisor/battery_monitor.h"

static uint8_t vbat_low = 1U;

uint8_t BatteryMonitor_IsLow(void)
{
    return vbat_low;
}

void BatteryMonitor_Update(float vbat)
{
    if (vbat < VBAT_ARM_MIN)
        vbat_low = 1U;
    else if (vbat > (VBAT_ARM_MIN + VBAT_ARM_HYST))
        vbat_low = 0U;
}
