/* =====================================================================
 * battery_monitor.c - co pin yeu (cam ARM)
 *   Tan so  : moi lan ADC xong (DMA half/full)
 *   Vao     : sensor.battery [V] (Drivers/Battery)
 *   Ra      : vbat_low -> flight_mode.c chan ARM tu SAFETY
 *   Goi boi : 6_Runtime/task_table.c -> handle_vbat_half/full
 * ===================================================================== */
#include "5_Supervisor/battery_monitor.h"

/* = 1 khi pin yeu (hoac chua do xong: LPF khoi dong tu 0 V) -> cam ARM */
static uint8_t vbat_low = 1U;

uint8_t Scheduler_IsVbatLow(void)
{
    return vbat_low;
}

/* Cap nhat co pin yeu, co tre: < MIN -> low, > MIN + HYST -> ok */
void BatteryMonitor_Update(float vbat)
{
    if (vbat < VBAT_ARM_MIN)
        vbat_low = 1U;
    else if (vbat > (VBAT_ARM_MIN + VBAT_ARM_HYST))
        vbat_low = 0U;
}
