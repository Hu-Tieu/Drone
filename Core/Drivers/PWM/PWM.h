#ifndef PWM_H
#define PWM_H

#include "stdint.h"

#define CCR_MIN 1000
#define CCR_MAX 2000

#define RC_CHANNELS 5
#define THROTTLE 2
#define ROLL     3
#define PITCH    1
#define YAW      0
#define SAFETY    4

/* ============================================================
 *                       MOTOR MAPPING
 * ============================================================ */
#define MOTOR_MAP_DEFAULT_FL  2U
#define MOTOR_MAP_DEFAULT_FR  3U
#define MOTOR_MAP_DEFAULT_BL  1U
#define MOTOR_MAP_DEFAULT_BR  4U

typedef enum {
    MOTOR_FL = 0,
    MOTOR_FR,
    MOTOR_BL,
    MOTOR_BR,
    MOTOR_IDX_COUNT
} MotorIndex_t;

#define PWM_CHANNEL_COUNT 4U

/* ============================================================
 *                         MOTOR TEST
 * ============================================================ */
typedef enum {
    MOTOR_TEST_TARGET_LOGICAL = 0,
    MOTOR_TEST_TARGET_CHANNEL = 1
} MotorTestTarget_t;

#define MOTOR_TEST_DUTY_MAX       0.30f
#define MOTOR_TEST_DURATION_MAX   3000U

#define MOTOR_TEST_STATUS_ACTIVE   0x80U
#define MOTOR_TEST_STATUS_CHANNEL  0x40U
#define MOTOR_TEST_STATUS_IDX_MASK 0x03U

/* ============================================================
 *                            API
 * ============================================================ */
void    PWM_Init(void);
void    PWM_CalibESC(void);
void    PWM_EarlySafe(void);
void    PWM_WriteAll(uint32_t FL_Motor, uint32_t FR_Motor, uint32_t BL_Motor, uint32_t BR_Motor);

uint8_t PWM_SetMotorMap(const uint8_t channel_1based[MOTOR_IDX_COUNT]);
void    PWM_GetMotorMap(uint8_t channel_1based[MOTOR_IDX_COUNT]);

uint8_t PWM_MotorTest_Start(MotorTestTarget_t target, uint8_t index, float duty,
                            uint16_t duration_ms, uint32_t now_ms);
void    PWM_MotorTest_Stop(void);
uint8_t PWM_MotorTest_IsActive(void);
uint8_t PWM_MotorTest_Run(uint32_t now_ms);
uint8_t PWM_MotorTest_Status(void);
uint16_t PWM_MotorTest_DutyX1000(void);

#endif
