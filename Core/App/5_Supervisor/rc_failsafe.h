#ifndef APP_5_SUPERVISOR_RC_FAILSAFE_H_
#define APP_5_SUPERVISOR_RC_FAILSAFE_H_

#include <stdint.h>
#include "flight_types.h"

/* ============================================================
 *                        RC FAILSAFE
 * ============================================================ */
#define RC_FS_CHANNEL              2U
#define RC_FS_RAW_LOW_US           950U
#define RC_FS_RAW_CLEAR_US         980U
#define RC_FS_CONFIRM_FRAMES       10U
#define RC_FS_NOFRAME_MS           250U
#define RC_FS_DESCENT_RATE         0.3f
#define RC_FS_NOALT_THRUST_RATIO   0.9f
#define RC_FS_LANDED_H_M           0.50f
#define RC_FS_LANDED_V_MS          0.1f
#define RC_FS_LANDED_THRUST_RATIO  0.7f
#define RC_FS_LANDED_MS            1000U
#define RC_FS_MAX_MS               60000U

#define RC_FS_SRC_SIGNAL           0x01U
#define RC_FS_SRC_NOFRAME          0x02U

#define RC_FS_DET_LANDED           0x10000UL
#define RC_FS_DET_TIMEOUT          0x20000UL
#define RC_FS_DET_ON_GROUND        0x40000UL

uint8_t RcFailsafe_OnFrame(ControlSystem_t *sys);
void RcFailsafe_Update(ControlSystem_t *sys, uint32_t now_ms);
uint8_t RcFailsafe_Active(void);
uint8_t RcFailsafe_Source(void);
uint8_t RcFailsafe_Descending(void);

#endif
