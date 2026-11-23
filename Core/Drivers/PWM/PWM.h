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

/* ================= MOTOR MAPPING =================
 * Motor logic (vi tri tren khung, mixer dung) -> kenh TIM2 (1..4).
 *   TIM2_CH1 = PA15 (MOTOR_1)   TIM2_CH2 = PB9  (MOTOR_2)
 *   TIM2_CH3 = PB10 (MOTOR_3)   TIM2_CH4 = PB2  (MOTOR_4)
 * Map co the doi realtime tu PC (RX_MOTOR_MAP_MAGIC), chi luu trong RAM.
 * Test xong mapping moi -> sua 4 dinh nghia nay de no thanh mac dinh khi boot. */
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

/* ================= MOTOR TEST =================
 * Quay 1 motor (cac motor khac o CCR_MIN) trong thoi gian gioi han.
 * Chi cho chay trong SYSTEM_MODE_TEST (kiem tra o rf24.c / scheduler). */
typedef enum {
    MOTOR_TEST_TARGET_LOGICAL = 0,  /* index = MotorIndex_t: di qua map -> kiem tra map */
    MOTOR_TEST_TARGET_CHANNEL = 1   /* index = kenh TIM2 0..3: bo qua map -> tim day */
} MotorTestTarget_t;

#define MOTOR_TEST_DUTY_MAX       0.30f   /* tran an toan [0..1] */
#define MOTOR_TEST_DURATION_MAX   3000U   /* ms */

/* Packet5.motor_test: bit7 active, bit6 = target CHANNEL, bit0..1 index */
#define MOTOR_TEST_STATUS_ACTIVE   0x80U
#define MOTOR_TEST_STATUS_CHANNEL  0x40U
#define MOTOR_TEST_STATUS_IDX_MASK 0x03U

/* ================= API ================= */
void    PWM_Init(void);
void    PWM_ESC_Calib(void);
/* Gia tri theo motor logic; driver tu dua ra dung kenh theo map hien tai */
void    PWM_Motor_Write_All(uint32_t FL_Motor, uint32_t FR_Motor, uint32_t BL_Motor, uint32_t BR_Motor);

/* channel_1based[MOTOR_FL..MOTOR_BR] = kenh 1..4, phai la hoan vi.
 * Hop le -> dua ca 4 kenh ve CCR_MIN, ap dung, tra 1. Khong hop le -> 0, giu map cu. */
uint8_t PWM_SetMotorMap(const uint8_t channel_1based[MOTOR_IDX_COUNT]);
void    PWM_GetMotorMap(uint8_t channel_1based[MOTOR_IDX_COUNT]);

/* duty <= 0 -> dung. Tra 1 neu tham so hop le (duty bi kep ve MOTOR_TEST_DUTY_MAX,
 * duration kep ve MOTOR_TEST_DURATION_MAX). Goi lai truoc khi het han = gia han. */
uint8_t PWM_MotorTest_Start(MotorTestTarget_t target, uint8_t index, float duty,
                            uint16_t duration_ms, uint32_t now_ms);
void    PWM_MotorTest_Stop(void);
uint8_t PWM_MotorTest_IsActive(void);
/* Dang test -> xuat PWM test va tra 1; het han -> dung, 4 kenh ve CCR_MIN, tra 0 */
uint8_t PWM_MotorTest_Run(uint32_t now_ms);
uint8_t PWM_MotorTest_Status(void);        /* MOTOR_TEST_STATUS_* */
uint16_t PWM_MotorTest_DutyX1000(void);

#endif
