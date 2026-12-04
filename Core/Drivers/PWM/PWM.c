#include "PWM.h"
#include "tim.h"

static volatile uint32_t *const channel_ccr[PWM_CHANNEL_COUNT] = {
    &TIM2->CCR1, &TIM2->CCR2, &TIM2->CCR3, &TIM2->CCR4
};

static uint8_t motor_map[MOTOR_IDX_COUNT] = {
    MOTOR_MAP_DEFAULT_FL - 1U,
    MOTOR_MAP_DEFAULT_FR - 1U,
    MOTOR_MAP_DEFAULT_BL - 1U,
    MOTOR_MAP_DEFAULT_BR - 1U,
};

typedef struct {
    uint8_t  active;
    uint8_t  target;
    uint8_t  index;
    uint8_t  channel;
    uint32_t ccr;
    uint16_t duty_x1000;
    uint32_t start_ms;
    uint32_t duration_ms;
} MotorTest_t;

static MotorTest_t motor_test = {0};

/* ============================================================
 *                      HELPER FUNCTIONS
 * ============================================================ */

static void PWM_All_Min(void)
{
    for (uint8_t ch = 0U; ch < PWM_CHANNEL_COUNT; ch++)
    {
        *channel_ccr[ch] = CCR_MIN;
    }
}

/* ============================================================
 *                         EARLY SAFE
 * ============================================================ */
static void pin_out_low(GPIO_TypeDef *port, uint32_t pin)
{
    const uint32_t s2 = pin * 2U;
    port->BSRR = (1UL << (pin + 16U));
    port->OTYPER &= ~(1UL << pin);
    port->PUPDR = (port->PUPDR & ~(3UL << s2)) | (2UL << s2);
    port->MODER = (port->MODER & ~(3UL << s2)) | (1UL << s2);
}

void PWM_EarlySafe(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
    (void)RCC->AHB1ENR;
    pin_out_low(GPIOA, 15U);
    pin_out_low(GPIOB, 9U);
    pin_out_low(GPIOB, 10U);
    pin_out_low(GPIOB, 2U);
}

/* ============================================================
 *                            INIT
 * ============================================================ */
void PWM_Init(void)
{
    PWM_All_Min();

    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);
}

/* ============================================================
 *                         RC COMMAND
 * ============================================================ */
void PWM_CalibESC(void)
{
    PWM_WriteAll(CCR_MAX, CCR_MAX, CCR_MAX, CCR_MAX);
    HAL_Delay(3000);

    PWM_WriteAll(CCR_MIN, CCR_MIN, CCR_MIN, CCR_MIN);
    HAL_Delay(6000);
}

void PWM_WriteAll(uint32_t FL_Motor, uint32_t FR_Motor, uint32_t BL_Motor, uint32_t BR_Motor)
{
    *channel_ccr[motor_map[MOTOR_FL]] = FL_Motor;
    *channel_ccr[motor_map[MOTOR_FR]] = FR_Motor;
    *channel_ccr[motor_map[MOTOR_BL]] = BL_Motor;
    *channel_ccr[motor_map[MOTOR_BR]] = BR_Motor;
}

/* ============================================================
 *                         MOTOR MAP
 * ============================================================ */
uint8_t PWM_SetMotorMap(const uint8_t channel_1based[MOTOR_IDX_COUNT])
{
    if (channel_1based == 0)
    {
        return 0U;
    }

    uint8_t used = 0U;
    for (uint8_t m = 0U; m < MOTOR_IDX_COUNT; m++)
    {
        const uint8_t ch = channel_1based[m];
        if ((ch < 1U) || (ch > PWM_CHANNEL_COUNT) || ((used & (1U << (ch - 1U))) != 0U))
        {
            return 0U;
        }
        used |= (uint8_t)(1U << (ch - 1U));
    }

    PWM_All_Min();
    for (uint8_t m = 0U; m < MOTOR_IDX_COUNT; m++)
    {
        motor_map[m] = (uint8_t)(channel_1based[m] - 1U);
    }

    if ((motor_test.active != 0U) && (motor_test.target == MOTOR_TEST_TARGET_LOGICAL))
    {
        motor_test.channel = motor_map[motor_test.index];
    }
    return 1U;
}

void PWM_GetMotorMap(uint8_t channel_1based[MOTOR_IDX_COUNT])
{
    if (channel_1based == 0)
    {
        return;
    }
    for (uint8_t m = 0U; m < MOTOR_IDX_COUNT; m++)
    {
        channel_1based[m] = (uint8_t)(motor_map[m] + 1U);
    }
}

/* ============================================================
 *                         MOTOR TEST
 * ============================================================ */
uint8_t PWM_MotorTest_Start(MotorTestTarget_t target, uint8_t index, float duty,
                            uint16_t duration_ms, uint32_t now_ms)
{
    if (!(duty > 0.0f) || (duration_ms == 0U))
    {
        PWM_MotorTest_Stop();
        return 1U;
    }
    if (((target != MOTOR_TEST_TARGET_LOGICAL) && (target != MOTOR_TEST_TARGET_CHANNEL)) ||
        (index >= MOTOR_IDX_COUNT))
    {
        return 0U;
    }
    if (duty > MOTOR_TEST_DUTY_MAX)
    {
        duty = MOTOR_TEST_DUTY_MAX;
    }
    if (duration_ms > MOTOR_TEST_DURATION_MAX)
    {
        duration_ms = MOTOR_TEST_DURATION_MAX;
    }

    const uint8_t channel = (target == MOTOR_TEST_TARGET_LOGICAL) ? motor_map[index] : index;

    if ((motor_test.active != 0U) && (motor_test.channel != channel))
    {
        PWM_All_Min();
    }

    motor_test.target      = (uint8_t)target;
    motor_test.index       = index;
    motor_test.channel     = channel;
    motor_test.ccr         = (uint32_t)(duty * (float)(CCR_MAX - CCR_MIN) + (float)CCR_MIN);
    motor_test.duty_x1000  = (uint16_t)(duty * 1000.0f + 0.5f);
    motor_test.start_ms    = now_ms;
    motor_test.duration_ms = duration_ms;
    motor_test.active      = 1U;
    return 1U;
}

void PWM_MotorTest_Stop(void)
{
    if (motor_test.active != 0U)
    {
        PWM_All_Min();
    }
    motor_test.active = 0U;
    motor_test.duty_x1000 = 0U;
}

uint8_t PWM_MotorTest_IsActive(void)
{
    return motor_test.active;
}

uint8_t PWM_MotorTest_Run(uint32_t now_ms)
{
    if (motor_test.active == 0U)
    {
        return 0U;
    }
    if ((now_ms - motor_test.start_ms) >= motor_test.duration_ms)
    {
        PWM_MotorTest_Stop();
        return 0U;
    }
    for (uint8_t ch = 0U; ch < PWM_CHANNEL_COUNT; ch++)
    {
        *channel_ccr[ch] = (ch == motor_test.channel) ? motor_test.ccr : CCR_MIN;
    }
    return 1U;
}

uint8_t PWM_MotorTest_Status(void)
{
    if (motor_test.active == 0U)
    {
        return 0U;
    }
    return (uint8_t)(MOTOR_TEST_STATUS_ACTIVE |
                     ((motor_test.target == MOTOR_TEST_TARGET_CHANNEL) ? MOTOR_TEST_STATUS_CHANNEL : 0U) |
                     (motor_test.index & MOTOR_TEST_STATUS_IDX_MASK));
}

uint16_t PWM_MotorTest_DutyX1000(void)
{
    return motor_test.duty_x1000;
}
