#ifndef APP_3_CONTROL_POSITION_HOLD_H_
#define APP_3_CONTROL_POSITION_HOLD_H_

#include <stdint.h>
#include "flight_types.h"

/* ============================================================
 *            GPS-HOLD (GIU VI TRI NGANG THEO EKF19)
 * ============================================================ */
#define POS_KP                 0.4f
#define POS_VEL_KP             1.5f
#define POS_VEL_KI             0.2f
#define POS_VEL_I_MAX          1.0f
#define POS_VMAX               1.0f
#define POS_ACC_MAX            2.0f
#define POS_TILT_MAX_RAD       0.17453293f
#define POS_STICK_DEADBAND     0.05f
#define POS_REENGAGE_V         0.3f
#define POS_GPS_FRESH_T01      5000U
#define POS_JUMP_M             0.5f
#define POS_ENGAGE_BLEND_S     0.5f
#define POS_RELEASE_S          1.0f
#define POS_SP_LEASH_M         3.0f

#define POS_FLAG_ENABLED       0x01U
#define POS_FLAG_ENGAGED       0x02U
#define POS_FLAG_VALID         0x04U
#define POS_FLAG_OVERRIDE      0x08U
#define POS_FLAG_RELEASING     0x10U
#define POS_FLAG_WAIT_STILL    0x20U
#define POS_FLAG_ALLOW         0x40U

#define POS_WHY_NOT_GPS_NAV    0x01U
#define POS_WHY_INS            0x02U
#define POS_WHY_GPS_STALE      0x04U
#define POS_WHY_GPS_BAD        0x08U
#define POS_WHY_NOT_FINITE     0x10U
#define POS_WHY_NO_ALT_HOLD    0x20U
#define POS_WHY_NOT_FLYING     0x40U

typedef struct {
    uint8_t enabled;
    uint8_t engaged;
    uint8_t valid;
    uint8_t override;
    uint8_t releasing;
    uint8_t wait_still;
    uint8_t allow;
    uint8_t why;
    uint8_t run_id;
    uint8_t has_prev;
    uint8_t n_engage;
    uint8_t n_release;
    uint8_t n_jump;
    float sp[2];
    float p[2];
    float v[2];
    float p_prev[2];
    float v_sp[2];
    float a_cmd[2];
    float i_v[2];
    float roll;
    float pitch;
    float blend;
    float release_t;
    float roll_rel;
    float pitch_rel;
} PosHold_t;

void PosHold_Reset(PosHold_t *h);
uint8_t PosHold_Command(uint8_t on);
void PosHold_Update(ControlSystem_t *sys, uint8_t allow, uint8_t airborne);
uint8_t PosHold_Flags(const PosHold_t *h);

#endif
