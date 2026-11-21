#ifndef ACCEL_OFFSET_H
#define ACCEL_OFFSET_H

#include <stdint.h>

/* 1 = offset accel lay tu PC (goi RX_RESET_SENSORS_ID + RX_ACCEL_OFFSET_MAGIC, rf24.h),
 *     lenh reset goc KHONG ghi de accel_offset theo mat dat nua.
 * 0 = hanh vi cu: reset goc tinh accel_offset tu mat dat hien tai. */
#define ACCEL_OFFSET_FROM_PC_ENABLE   1U

/* Gia tri int16 gui tu PC = offset [m/s^2] * ACCEL_OFFSET_RX_SCALE
 * -> do phan giai 0.001 m/s^2, gioi han +-32.767 m/s^2 */
#define ACCEL_OFFSET_RX_SCALE         1000.0f
/* Trim roll/pitch gui tu PC: int16 = goc [deg] * ACCEL_TRIM_RX_SCALE (0.01 deg) */
#define ACCEL_TRIM_RX_SCALE           100.0f
/* 1 = dung trim level tu PC. 0 = bo qua trim + lenh lay trim, moi goi offset
 * deu lay mau goc lai nhu ban truoc khi co trim (de so sanh A/B). */
#define ANGLE_TRIM_ENABLE             1U

typedef enum
{
    ACCEL_OFFSET_AXIS_X = 0,
    ACCEL_OFFSET_AXIS_Y = 1,
    ACCEL_OFFSET_AXIS_Z = 2
} AccelOffsetAxis_t;

/* accel = do_duoc + offset (cong trong imu_apply_accel).
 * Offset duoc giu trong bien static cua module nen khong bi xoa khi
 * reset sensor (memset sys). Mat khi tat nguon. */
void  AccelOffset_Set(AccelOffsetAxis_t axis, float offset_m_s2);
float AccelOffset_Get(AccelOffsetAxis_t axis);

/* Co "da nhan offset tu PC": = 0 khi khoi dong va sau moi lan reset sensor.
 * Khi = 0 thi cam chuyen sang SYSTEM_MODE_FLIGHT.
 * Neu ACCEL_OFFSET_FROM_PC_ENABLE = 0 thi luon coi la hop le. */
/* Trim level [rad]: goc IMU doc duoc khi mat phang motor nam ngang.
 * Goc dua cho vong angle = goc uoc luong - trim. Giu qua reset sensor. */
void  AccelOffset_SetTrim(float roll_rad, float pitch_rad);
float AccelOffset_GetTrimRoll(void);
float AccelOffset_GetTrimPitch(void);

void    AccelOffset_MarkValid(void);
void    AccelOffset_Invalidate(void);
uint8_t AccelOffset_IsValid(void);

#endif /* ACCEL_OFFSET_H */
