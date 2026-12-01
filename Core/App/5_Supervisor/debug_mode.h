#ifndef APP_5_SUPERVISOR_DEBUG_MODE_H_
#define APP_5_SUPERVISOR_DEBUG_MODE_H_

#include <stdint.h>
#include "flight_types.h"

#define DEBUG_DUTY_MAX          0.60f
#define DEBUG_SLEW_PER_S        0.50f
#define DEBUG_HEARTBEAT_MS      300U

#define DEBUG_FLAG_HB_OK        0x01U
#define DEBUG_FLAG_SLEWING      0x02U
#define DEBUG_FLAG_CLIPPED      0x04U
#define DEBUG_FLAG_VBAT_CUT     0x08U
#define DEBUG_FLAG_SPINNING     0x10U

uint8_t  DebugMode_Command(const float duty[4], uint32_t now_ms);
void     DebugMode_Stop(void);
void     DebugMode_Run(MotorCommand_t *u_esc, float dt, uint32_t now_ms, uint8_t vbat_low);

void     DebugMode_MagSample(void);
uint16_t DebugMode_MagSeq(void);

float    DebugMode_Applied(uint8_t i);
float    DebugMode_Target(uint8_t i);
uint8_t  DebugMode_Flags(void);
uint16_t DebugMode_HeartbeatAgeMs(uint32_t now_ms);
uint8_t  DebugMode_CommandCount(void);

#endif
