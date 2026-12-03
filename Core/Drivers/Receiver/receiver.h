#ifndef __RECEIVER_H
#define __RECEIVER_H

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

typedef enum SystemMode_t SystemMode_t;

#define IBUS_FRAME_SIZE   32
#define RX_BUFFER_SIZE    128
#define IBUS_CHANNELS     14
#define IBUS_VALUE_MASK   0x0FFFU

typedef struct
{
    float    channel[IBUS_CHANNELS];
    uint16_t raw_us[IBUS_CHANNELS];
} IBUS_ChannelData;

#include "main.h"

SystemMode_t Receiver_DecodeMode(const IBUS_ChannelData *ch);

#define IBUS_LINK_TIMEOUT_MS   100U

typedef struct
{
    UART_HandleTypeDef *huart;

    uint8_t  dma_buffer[RX_BUFFER_SIZE];
    uint16_t old_pos;

    uint32_t frames_ok;
    uint32_t resync_bytes;
    uint32_t crc_errors;
    uint32_t restarts;
    uint32_t last_frame_tick;
} Receiver_HandleTypeDef;

extern Receiver_HandleTypeDef g_receiver;

void Receiver_Init(Receiver_HandleTypeDef *hrx,
                   UART_HandleTypeDef *huart);

bool Receiver_ProcessIBUS(Receiver_HandleTypeDef *hrx,
                          IBUS_ChannelData *ch);

uint8_t Receiver_CheckLink(Receiver_HandleTypeDef *hrx);

#endif