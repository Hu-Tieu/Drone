#include "accel_offset.h"
#include "Config/vehicle_params.h"

static volatile float g_accel_offset[3] = {
    ACCEL_OFFSET_X_DEFAULT, ACCEL_OFFSET_Y_DEFAULT, ACCEL_OFFSET_Z_DEFAULT
};
static volatile uint8_t g_accel_offset_valid = 0U;
static volatile float g_trim_roll = 0.0f;
static volatile float g_trim_pitch = 0.0f;

void AccelOffset_Set(AccelOffsetAxis_t axis, float offset_m_s2)
{
    if ((uint32_t)axis > (uint32_t)ACCEL_OFFSET_AXIS_Z)
        return;

    g_accel_offset[axis] = offset_m_s2;
}

float AccelOffset_Get(AccelOffsetAxis_t axis)
{
    if ((uint32_t)axis > (uint32_t)ACCEL_OFFSET_AXIS_Z)
        return 0.0f;

    return g_accel_offset[axis];
}

void AccelOffset_SetTrim(float roll_rad, float pitch_rad)
{
    g_trim_roll = roll_rad;
    g_trim_pitch = pitch_rad;
}

float AccelOffset_GetTrimRoll(void)
{
    return g_trim_roll;
}

float AccelOffset_GetTrimPitch(void)
{
    return g_trim_pitch;
}

void AccelOffset_MarkValid(void)
{
    g_accel_offset_valid = 1U;
}

void AccelOffset_Invalidate(void)
{
    g_accel_offset_valid = 0U;
}

uint8_t AccelOffset_IsValid(void)
{
#if ACCEL_OFFSET_FROM_PC_ENABLE
    return g_accel_offset_valid;
#else
    return 1U;
#endif
}
