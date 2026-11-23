#ifndef __RECEIVER_H
#define __RECEIVER_H

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* Avoid circular include with controller_scheduler_tasks.h by forward-declaring SystemMode_t. */
typedef enum SystemMode_t SystemMode_t;

#define IBUS_FRAME_SIZE   32
#define RX_BUFFER_SIZE    128
#define IBUS_CHANNELS     14

typedef struct
{
    float channel[IBUS_CHANNELS];   // 0.0 – 1.0

} IBUS_ChannelData;


#include "main.h" // for SystemMode_t

/* Decode channels 4 and 5 into a SystemMode_t (6 states, mapped 0..5).
 * - channel[4]: two positions ~ 0.0 (low) or 1.0 (high)
 * - channel[5]: three positions ~ 0.0 (low), 0.5 (mid), 1.0 (high)
 * Returns a SystemMode_t corresponding to (ch4,ch5) combinations.
 */
SystemMode_t Receiver_Decode_CH45(const IBUS_ChannelData *ch);

/* Qua thoi gian nay khong co frame iBUS hop le -> khoi dong lai UART5 + DMA */
#define IBUS_LINK_TIMEOUT_MS   100U

typedef struct
{
    UART_HandleTypeDef *huart;

    uint8_t  dma_buffer[RX_BUFFER_SIZE];
    uint16_t old_pos;

    /* Chan doan (Live Expressions: g_receiver) */
    uint32_t frames_ok;      /* frame dung header + checksum */
    uint32_t resync_bytes;   /* byte bi bo khi tim lai header (lech frame / rac) */
    uint32_t crc_errors;     /* dung header nhung sai checksum */
    uint32_t restarts;       /* so lan watchdog khoi dong lai UART5 */
    uint32_t last_frame_tick;/* HAL_GetTick() luc nhan frame hop le cuoi */

} Receiver_HandleTypeDef;

/* Global receiver instance (moved from main.c). */
extern Receiver_HandleTypeDef g_receiver;

void Receiver_Init(Receiver_HandleTypeDef *hrx,
                   UART_HandleTypeDef *huart);

bool Receiver_ProcessIBUS(Receiver_HandleTypeDef *hrx,
                          IBUS_ChannelData *ch);

/* Goi dinh ky (lower loop): mat frame > IBUS_LINK_TIMEOUT_MS -> khoi dong lai
 * UART5 + DMA. Tra ve 1 neu link dang tot. */
uint8_t Receiver_CheckLink(Receiver_HandleTypeDef *hrx);

#endif