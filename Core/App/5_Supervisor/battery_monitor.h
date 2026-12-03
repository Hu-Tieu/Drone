#ifndef APP_5_SUPERVISOR_BATTERY_MONITOR_H_
#define APP_5_SUPERVISOR_BATTERY_MONITOR_H_

#include <stdint.h>

#define VBAT_ARM_MIN            10.9f
#define VBAT_ARM_HYST           0.1f
#define VBAT_STALE_MS           200U
#define VBAT_RESTART_MS         1000U

uint8_t BatteryMonitor_IsLow(void);
void BatteryMonitor_OnSample(float *vbat, uint8_t channel);
void BatteryMonitor_Service(uint32_t now_ms, uint8_t at_safety);

#endif
