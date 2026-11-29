#ifndef APP_5_SUPERVISOR_BATTERY_MONITOR_H_
#define APP_5_SUPERVISOR_BATTERY_MONITOR_H_

#include <stdint.h>

#define VBAT_ARM_MIN            10.9f
#define VBAT_ARM_HYST           0.1f

uint8_t BatteryMonitor_IsLow(void);
void BatteryMonitor_Update(float vbat);

#endif
