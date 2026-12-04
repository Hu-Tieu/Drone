#include "receiver.h"
#include "6_Runtime/scheduler.h"
#include "flight_system.h"
#include "usart.h"
#include "5_Supervisor/fault_report.h"

Receiver_HandleTypeDef g_receiver;
static RcSwitches_t rc_sw = {0U, 0U, 0U, 0U};

/* ============================================================
 *                            INIT
 * ============================================================ */

void Receiver_Init(Receiver_HandleTypeDef *hrx,
                   UART_HandleTypeDef *huart)
{
    hrx->huart = huart;
    hrx->old_pos = 0;
    hrx->last_frame_tick = HAL_GetTick();

    HAL_UART_DMAStop(hrx->huart);

    if (hrx->huart->hdmarx) {
        HAL_DMA_Abort(hrx->huart->hdmarx);
    }

    __HAL_UART_DISABLE(hrx->huart);

    __HAL_UART_CLEAR_OREFLAG(hrx->huart);
    __HAL_UART_CLEAR_FEFLAG(hrx->huart);
    __HAL_UART_CLEAR_NEFLAG(hrx->huart);
    __HAL_UART_CLEAR_PEFLAG(hrx->huart);
    __HAL_UART_CLEAR_IDLEFLAG(hrx->huart);

    volatile uint32_t tmp;
    tmp = hrx->huart->Instance->DR;
    (void)tmp;

    __HAL_UART_ENABLE(hrx->huart);

    const HAL_StatusTypeDef st = HAL_UART_Receive_DMA(hrx->huart,
                                                      hrx->dma_buffer,
                                                      RX_BUFFER_SIZE);
    if (st != HAL_OK)
        (void)Fault_Hal(FAULT_RC_RESTART, st, HAL_UART_GetError(hrx->huart));

    CLEAR_BIT(hrx->huart->Instance->CR3, USART_CR3_EIE);
    CLEAR_BIT(hrx->huart->Instance->CR1, USART_CR1_PEIE);
}

uint8_t Receiver_CheckLink(Receiver_HandleTypeDef *hrx)
{
    if ((hrx == NULL) || (hrx->huart == NULL))
        return 0U;

    if ((HAL_GetTick() - hrx->last_frame_tick) <= IBUS_LINK_TIMEOUT_MS)
        return 1U;

    hrx->restarts++;
    Fault_Report(FAULT_RC_RESTART, DRV_ERR_STALE, hrx->restarts);
    Receiver_Init(hrx, hrx->huart);
    return 0U;
}

/* ============================================================
 *                          CHECKSUM
 * ============================================================ */

static bool IBUS_Checksum(uint8_t *frame)
{
    uint16_t sum = 0;

    for (uint8_t i = 0; i < 30; i++)
        sum += frame[i];

    uint16_t checksum = 0xFFFF - sum;
    uint16_t received = frame[30] | (frame[31] << 8);

    return (checksum == received);
}

/* ============================================================
 *                          PROCESS
 * ============================================================ */

bool Receiver_ProcessIBUS(Receiver_HandleTypeDef *hrx,
                          IBUS_ChannelData *ch)
{
    uint16_t pos;
    uint16_t available;

    pos = RX_BUFFER_SIZE -
          __HAL_DMA_GET_COUNTER(hrx->huart->hdmarx);

    if (pos >= hrx->old_pos)
        available = pos - hrx->old_pos;
    else
        available = RX_BUFFER_SIZE - hrx->old_pos + pos;

    uint8_t frame[IBUS_FRAME_SIZE];
    bool got_frame = false;

    while (available >= IBUS_FRAME_SIZE)
    {
        if ((hrx->dma_buffer[hrx->old_pos] != 0x20U) ||
            (hrx->dma_buffer[(hrx->old_pos + 1U) % RX_BUFFER_SIZE] != 0x40U))
        {
            hrx->old_pos = (uint16_t)((hrx->old_pos + 1U) % RX_BUFFER_SIZE);
            available--;
            hrx->resync_bytes++;
            continue;
        }

        for (uint16_t i = 0; i < IBUS_FRAME_SIZE; i++)
        {
            frame[i] = hrx->dma_buffer[(hrx->old_pos + i) % RX_BUFFER_SIZE];
        }

        if (!IBUS_Checksum(frame))
        {
            hrx->old_pos = (uint16_t)((hrx->old_pos + 1U) % RX_BUFFER_SIZE);
            available--;
            hrx->crc_errors++;
            continue;
        }

        hrx->old_pos = (uint16_t)((hrx->old_pos + IBUS_FRAME_SIZE) % RX_BUFFER_SIZE);
        available = (uint16_t)(available - IBUS_FRAME_SIZE);

        for (uint8_t i = 0; i < IBUS_CHANNELS; i++)
        {
            uint16_t value = (uint16_t)((frame[2 + i*2] |
                                         (frame[3 + i*2] << 8)) & IBUS_VALUE_MASK);

            ch->raw_us[i] = value;
            float norm = ((float)value - 1000.0f) * 0.001f;

            if (norm < 0.0f) norm = 0.0f;
            if (norm > 1.0f) norm = 1.0f;

            ch->channel[i] = norm;
        }

        Receiver_DecodeSwitches(ch, &rc_sw);
        hrx->frames_ok++;
        hrx->last_frame_tick = HAL_GetTick();
        got_frame = true;
    }

    return got_frame;
}

static uint8_t sw2(float c)
{
    return (uint8_t)((c > 0.5f) ? 1U : 0U);
}

static uint8_t sw3(float c)
{
    if (c < 0.25f)
        return 0U;
    if (c < 0.75f)
        return 1U;
    return 2U;
}

void Receiver_DecodeSwitches(const IBUS_ChannelData *ch, RcSwitches_t *sw)
{
    sw->swa = sw2(ch->channel[RC_CH_SWA]);
    sw->swb = sw2(ch->channel[RC_CH_SWB]);
    sw->swc = sw3(ch->channel[RC_CH_SWC]);
    sw->swd = sw2(ch->channel[RC_CH_SWD]);
}

const RcSwitches_t *Receiver_Switches(void)
{
    return &rc_sw;
}

SystemMode_t Receiver_DecodeMode(const IBUS_ChannelData *ch)
{
    if (ch == NULL)
        return SYSTEM_MODE_SAFETY;

    RcSwitches_t sw;
    Receiver_DecodeSwitches(ch, &sw);

    if (sw.swa == 0U)
        return SYSTEM_MODE_SAFETY;
    if (sw.swb == 0U)
    {
        if (sw.swc == 0U)
            return SYSTEM_MODE_DEBUG;
        if (sw.swc == 1U)
            return SYSTEM_MODE_TEST;
        return SYSTEM_MODE_SAFETY;
    }
    if (sw.swc == RC_SWC_IDLE)
        return SYSTEM_MODE_IDLE;
    return SYSTEM_MODE_FLIGHT;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart5)
    {
        Scheduler_SetFlagFromISR(FLAG_RECEIVER_IBUS);
    }
}

void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart5)
    {
        Scheduler_SetFlagFromISR(FLAG_RECEIVER_IBUS);
    }
}