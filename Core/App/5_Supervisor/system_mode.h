#ifndef SYSTEM_MODE_H
#define SYSTEM_MODE_H

#include <stdint.h>

typedef enum SystemMode_t
{
    SYSTEM_MODE_SAFETY = 0,
    SYSTEM_MODE_SAFETY1,
    SYSTEM_MODE_RESERVED,
    SYSTEM_MODE_TEST,
    SYSTEM_MODE_IDLE,
    SYSTEM_MODE_FLIGHT,
} SystemMode_t;

typedef struct {
    uint8_t enable_rate;
    uint8_t enable_angle;
    uint8_t enable_velocity;
    uint8_t enable_position;
    uint8_t enable_motor_output;
} ModeConfig_t;

extern const ModeConfig_t mode_table[];

#endif
