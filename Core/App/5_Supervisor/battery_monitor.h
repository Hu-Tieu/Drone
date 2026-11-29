#ifndef APP_5_SUPERVISOR_BATTERY_MONITOR_H_
#define APP_5_SUPERVISOR_BATTERY_MONITOR_H_

/* Giam sat pin: cam ARM khi pin yeu. */
#include <stdint.h>

/* Duoi nguong nay: cam ARM (giu SAFETY). Tre de khong nhay trang thai quanh nguong. */
#define VBAT_ARM_MIN            10.9f
#define VBAT_ARM_HYST           0.1f

/* 1 = pin < VBAT_ARM_MIN (co tre), dang cam ARM. Mac dinh 1 khi chua do xong. */
uint8_t Scheduler_IsVbatLow(void);
/* Cap nhat co pin yeu tu dien ap moi do [V] */
void BatteryMonitor_Update(float vbat);

#endif /* APP_5_SUPERVISOR_BATTERY_MONITOR_H_ */
