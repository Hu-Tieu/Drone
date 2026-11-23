#include "receiver.h"
#include "controller_scheduler.h"
#include "controller_scheduler_tasks.h"
#include "usart.h"

/* Global receiver instance used by scheduler/tasks. */
Receiver_HandleTypeDef g_receiver;

/* ================= INIT ================= */

void Receiver_Init(Receiver_HandleTypeDef *hrx,
                   UART_HandleTypeDef *huart)
{
    hrx->huart = huart;
    hrx->old_pos = 0;
    hrx->last_frame_tick = HAL_GetTick();

    /* 1. Stop UART DMA (đúng cách) */
    HAL_UART_DMAStop(hrx->huart);

    /* 2. Abort DMA (đảm bảo sạch) */
    if (hrx->huart->hdmarx) {
        HAL_DMA_Abort(hrx->huart->hdmarx);
    }

    /* 3. Disable UART */
    __HAL_UART_DISABLE(hrx->huart);

    /* 4. Clear ALL flags */
    __HAL_UART_CLEAR_OREFLAG(hrx->huart);
    __HAL_UART_CLEAR_FEFLAG(hrx->huart);
    __HAL_UART_CLEAR_NEFLAG(hrx->huart);
    __HAL_UART_CLEAR_PEFLAG(hrx->huart);
    __HAL_UART_CLEAR_IDLEFLAG(hrx->huart);

    /* 5. Flush DR */
    volatile uint32_t tmp;
    tmp = hrx->huart->Instance->DR;
    (void)tmp;

    /* 6. Re-enable UART */
    __HAL_UART_ENABLE(hrx->huart);

    /* 7. Restart DMA */
    HAL_UART_Receive_DMA(hrx->huart,
                         hrx->dma_buffer,
                         RX_BUFFER_SIZE);

    /* 8. Tat ngat loi UART (ORE/FE/NE/PE). Che do DMA, HAL coi moi loi la
     * "blocking" -> huy DMA nhan va KHONG tu chay lai -> mat iBUS vinh vien
     * chi vi 1 byte nhieu. Tat di thi DMA circular cu chay, frame hong da co
     * checksum loai. */
    CLEAR_BIT(hrx->huart->Instance->CR3, USART_CR3_EIE);
    CLEAR_BIT(hrx->huart->Instance->CR1, USART_CR1_PEIE);
}

uint8_t Receiver_CheckLink(Receiver_HandleTypeDef *hrx)
{
    if ((hrx == NULL) || (hrx->huart == NULL))
        return 0U;

    if ((HAL_GetTick() - hrx->last_frame_tick) <= IBUS_LINK_TIMEOUT_MS)
        return 1U;

    /* Khong co frame hop le: DMA co the da dung (loi UART) -> khoi dong lai.
     * Receiver_Init dat lai last_frame_tick -> lan sau cho them 1 chu ky. */
    hrx->restarts++;
    Receiver_Init(hrx, hrx->huart);
    return 0U;
}

/* ================= CHECKSUM ================= */

static bool IBUS_Checksum(uint8_t *frame)
{
    uint16_t sum = 0;

    for (uint8_t i = 0; i < 30; i++)
        sum += frame[i];

    uint16_t checksum = 0xFFFF - sum;
    uint16_t received = frame[30] | (frame[31] << 8);

    return (checksum == received);
}

/* ================= PROCESS ================= */

bool Receiver_ProcessIBUS(Receiver_HandleTypeDef *hrx,
                          IBUS_ChannelData *ch)
{
    uint16_t pos;
    uint16_t available;

    /* DMA current write position */
    pos = RX_BUFFER_SIZE -
          __HAL_DMA_GET_COUNTER(hrx->huart->hdmarx);

    /* Calculate available bytes */
    if (pos >= hrx->old_pos)
        available = pos - hrx->old_pos;
    else
        available = RX_BUFFER_SIZE - hrx->old_pos + pos;

    uint8_t frame[IBUS_FRAME_SIZE];
    bool got_frame = false;

    /* Quet het du lieu moi. DMA co the bat dau GIUA 1 frame (reset STM32 khi
     * receiver dang phat) -> khong nhay co dinh 32 byte (se lech mai mai), ma
     * khi sai header / checksum thi dich 1 byte de tim lai dau frame. */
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
            /* 0x20 0x40 nam giua du lieu, khong phai dau frame that */
            hrx->old_pos = (uint16_t)((hrx->old_pos + 1U) % RX_BUFFER_SIZE);
            available--;
            hrx->crc_errors++;
            continue;
        }

        hrx->old_pos = (uint16_t)((hrx->old_pos + IBUS_FRAME_SIZE) % RX_BUFFER_SIZE);
        available = (uint16_t)(available - IBUS_FRAME_SIZE);

        /* Parse & normalize (frame sau ghi de frame truoc -> giu ban moi nhat) */
        for (uint8_t i = 0; i < IBUS_CHANNELS; i++)
        {
            uint16_t value =
                frame[2 + i*2] |
                (frame[3 + i*2] << 8);

            /* 1000–2000 → 0–1 */
            float norm = ((float)value - 1000.0f) * 0.001f;

            if (norm < 0.0f) norm = 0.0f;
            if (norm > 1.0f) norm = 1.0f;

            ch->channel[i] = norm;
        }

        hrx->frames_ok++;
        hrx->last_frame_tick = HAL_GetTick();
        got_frame = true;
    }

    return got_frame;
}

SystemMode_t Receiver_Decode_CH45(const IBUS_ChannelData *ch)
{
    if (ch == NULL)
        return SYSTEM_MODE_SAFETY;

    float c4 = ch->channel[4];
    float c5 = ch->channel[5];

    /* classify c4: low(0) or high(1) */
    int c4_i = (c4 > 0.5f) ? 1 : 0;

    /* classify c5: 0.0 -> 0, 0.5 -> 1, 1.0 -> 2 (use thresholds) */
    int c5_i;
    if (c5 < 0.25f)
        c5_i = 0;
    else if (c5 < 0.75f)
        c5_i = 1;
    else
        c5_i = 2;

    /* combine: state = c4_i * 3 + c5_i -> 0..5, map directly to SystemMode_t */
    int state = c4_i * 3 + c5_i;
    if (state < 0 || state > 5)
        return SYSTEM_MODE_SAFETY;
    return (SystemMode_t)state;
}

/* Called by HAL when UART DMA reception completes (circular buffer wrap).
 * Set scheduler flag from ISR so main loop can process frames.
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart5)
    {
        Scheduler_SetFlagFromISR(FLAG_RECEIVER_IBUS);
    }
}

/* Also handle half-complete if needed by the DMA configuration. */
void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart5)
    {
        Scheduler_SetFlagFromISR(FLAG_RECEIVER_IBUS);
    }
}