#ifndef ACCEL_OFFSET_H
#define ACCEL_OFFSET_H

#include <stdint.h>

#define ACCEL_OFFSET_FROM_PC_ENABLE   1U

#define ACCEL_OFFSET_RX_SCALE         1000.0f
#define ACCEL_TRIM_RX_SCALE           100.0f
#define ANGLE_TRIM_ENABLE             1U

typedef enum
{
    ACCEL_OFFSET_AXIS_X = 0,
    ACCEL_OFFSET_AXIS_Y = 1,
    ACCEL_OFFSET_AXIS_Z = 2
} AccelOffsetAxis_t;

void  AccelOffset_Set(AccelOffsetAxis_t axis, float offset_m_s2);
float AccelOffset_Get(AccelOffsetAxis_t axis);

void  AccelOffset_SetTrim(float roll_rad, float pitch_rad);
float AccelOffset_GetTrimRoll(void);
float AccelOffset_GetTrimPitch(void);

void    AccelOffset_MarkValid(void);
void    AccelOffset_Invalidate(void);
uint8_t AccelOffset_IsValid(void);

#endif
