#ifndef APP_5_SUPERVISOR_SYSTEM_WATCHDOG_H_
#define APP_5_SUPERVISOR_SYSTEM_WATCHDOG_H_

void Safety_StartWatchdog(void);
void Safety_KickWatchdog(void);
void Safety_StopMotorsRaw(void);

#endif
