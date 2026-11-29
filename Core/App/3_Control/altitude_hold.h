#ifndef APP_3_CONTROL_ALTITUDE_HOLD_H_
#define APP_3_CONTROL_ALTITUDE_HOLD_H_

#include "flight_types.h"
#include "Lib/pid.h"

/* ============================================================
 * Vong giu do cao (chi trong SYSTEM_MODE_FLIGHT, khi da bay)
 * ============================================================ */
#define ALT_POS_KP               1.0f
#define ALT_VEL_KP               3.0f
#define ALT_VEL_KI               1.0f
#define ALT_VEL_KD               0.0f
#define ALT_VZ_MAX               0.6f
#define ALT_ACC_MAX              3.0f
#define ALT_CLIMB_RATE_MAX       0.5f
#define ALT_DESCEND_RATE_MAX     0.4f
#define ALT_STICK_CENTER         0.5f
#define ALT_STICK_CENTER_MIN     0.35f
#define ALT_STICK_CENTER_MAX     0.65f
#define ALT_STICK_DEADBAND       0.1f
#define ALT_STICK_CUT            0.08f
#define ALT_SP_LEASH_M           0.5f
#define ALT_THRUST_MIN_RATIO     0.6f
#define ALT_THRUST_MAX_RATIO     1.6f
#define ALT_ENGAGE_MIN_H_M       0.35f
#define ALT_ENGAGE_BLEND_S       0.5f
#define ALT_ENGAGE_LEAD_S        0.5f
#define ALT_ENGAGE_LEAD_MAX_M    0.3f
#define ALT_RELEASE_S            1.0f

typedef struct {
    PID_t vx;
    PID_t vy;
    PID_t vz;
} VelocityController_t;

typedef struct {
    PID_t x;
    PID_t y;
    PID_t z;
} PositionController_t;

typedef struct {
    uint8_t engaged;
    float   hover_thrust;
    float   thrust_engage;
    float   blend;
    uint8_t releasing;
    float   release_t;
    float   thrust_release;
    float   stick_center;
} AltHold_t;

void AltHold_Update(ControlSystem_t *sys, uint8_t allow, uint8_t airborne);

#endif
