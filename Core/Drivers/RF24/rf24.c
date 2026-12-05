#include "main.h"
#include "rf24.h"
#include "TOF/tof.h"
#include "6_Runtime/scheduler.h"
#include "IMU/accel_offset.h"
#include "IMU/imu.h"
#include "PWM/PWM.h"
#include "5_Supervisor/debug_mode.h"
#include "5_Supervisor/fault_report.h"
#include "5_Supervisor/rc_failsafe.h"
#include "5_Supervisor/arm_check.h"
#include "5_Supervisor/health.h"
#include "telem_blocks.h"
#include "telem_vars.h"
#include "1_Estimation/sensor_prefilter.h"
#include "1_Estimation/ins_ekf/ins_app.h"
#include "Receiver/receiver.h"
#include <string.h>
#include <stddef.h>
#include <math.h>
#include "rf24_internal.h"

extern SPI_HandleTypeDef hspi1;

static ControlSystem_t *g_rf24_sys = NULL;
static PidRxAssembler_t g_pid_rx = {0};
static uint16_t g_rf_max_rt_count = 0U;

uint16_t NRF24_MaxRtCount(void)
{
    return g_rf_max_rt_count;
}

volatile uint8_t sending = 0;
uint16_t sequence = 0;

/* ==== TX FRAME TIMING ==== */
static uint32_t g_tx_t0_cyc = 0U;
static uint32_t g_tx_last_start_cyc = 0U;
static uint16_t g_tx_max_us = 0U;
static uint16_t g_tx_max_win = 0U;
static uint32_t g_tx_win_ms = 0U;

uint16_t NRF24_TxMaxUs(void)
{
    return g_tx_max_us;
}

static void rf24_tx_done(void)
{
    const uint32_t us = (DWT->CYCCNT - g_tx_t0_cyc) / (SystemCoreClock / 1000000U);
    const uint16_t u = (us > 0xFFFFU) ? 0xFFFFU : (uint16_t)us;
    if (u > g_tx_max_win)
        g_tx_max_win = u;
    const uint32_t now = HAL_GetTick();
    if ((now - g_tx_win_ms) >= 1000U)
    {
        g_tx_max_us = g_tx_max_win;
        g_tx_max_win = 0U;
        g_tx_win_ms = now;
    }
}

#define RF24_TX_STUCK_TIMEOUT_MS   500U
#define RF24_CMD_CHUNK0_LEN        32U
#define RF24_CMD_CHUNK1_LEN        10U
_Static_assert(RF24_CMD_CHUNK0_LEN + RF24_CMD_CHUNK1_LEN == sizeof(RxPidRateAngle_t),
               "Command chunks must add up to the 42-byte command");
_Static_assert(sizeof(AckPayload_t) != RF24_CMD_CHUNK0_LEN &&
               sizeof(AckPayload_t) != RF24_CMD_CHUNK1_LEN,
               "Status ACK length must differ from command chunk lengths");

uint8_t readReg(uint8_t reg);

static uint32_t g_rf24_tx_started_at_ms = 0U;

/* ============================================================
 *                     SPI DMA (TX PAYLOAD)
 * ============================================================ */
#define RF24_DMA_PARTS            3U
#define RF24_DMA_WAIT_TIMEOUT_MS  2U

static uint8_t g_rf24_tx_buf[RF24_DMA_PARTS][33];
static volatile uint8_t g_rf24_dma_part = 0U;

static void rf24_dma_abort(void)
{
    (void)HAL_SPI_Abort(&hspi1);
    RF24_CSN_HIGH();
    g_rf24_dma_part = 0U;
    sending = 0U;
}

static void rf24_spi_begin(void)
{
    if (g_rf24_dma_part != 0U)
    {
        const uint32_t t0 = HAL_GetTick();
        while (g_rf24_dma_part != 0U)
        {
            if ((HAL_GetTick() - t0) > RF24_DMA_WAIT_TIMEOUT_MS)
            {
                Fault_Report(FAULT_SPI1, DRV_ERR_TIMEOUT, g_rf24_dma_part);
                rf24_dma_abort();
                break;
            }
        }
    }
    RF24_CSN_LOW();
}

static DrvStatus_t rf24_dma_start(uint8_t part)
{
    g_rf24_dma_part = (uint8_t)(part + 1U);
    RF24_CSN_LOW();
    const HAL_StatusTypeDef st = HAL_SPI_Transmit_DMA(&hspi1, g_rf24_tx_buf[part], sizeof(g_rf24_tx_buf[part]));
    if (st != HAL_OK)
    {
        RF24_CSN_HIGH();
        g_rf24_dma_part = 0U;
        sending = 0U;
        return Fault_Hal(FAULT_SPI1, st, HAL_SPI_GetError(&hspi1));
    }
    return DRV_OK;
}

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if ((hspi != &hspi1) || (g_rf24_dma_part == 0U))
        return;
    RF24_CSN_HIGH();
    if (g_rf24_dma_part < RF24_DMA_PARTS)
    {
        (void)rf24_dma_start(g_rf24_dma_part);
    }
    else
    {
        g_rf24_dma_part = 0U;
        RF24_CE_HIGH();
    }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi == &hspi1)
        Fault_Report(FAULT_SPI1, DRV_ERR_BUS, hspi->ErrorCode);
    if ((hspi != &hspi1) || (g_rf24_dma_part == 0U))
        return;
    RF24_CSN_HIGH();
    g_rf24_dma_part = 0U;
    sending = 0U;
}

/* ============================================================
 *                        SPI TRANSFER
 * ============================================================ */

static uint8_t spi(uint8_t data)
{
    uint8_t rx = 0xFFU;

    const HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi1, &data, &rx, 1, 10U);
    if (st != HAL_OK)
        (void)Fault_Hal(FAULT_SPI1, st, HAL_SPI_GetError(&hspi1));

    return rx;
}

/* ============================================================
 *                       REGISTER WRITE
 * ============================================================ */
uint8_t readReg(uint8_t reg)
{
    uint8_t tx[2];
    uint8_t rx[2] = {0xFFU, 0xFFU};

    tx[0] = 0x00 | (reg & 0x1F);
    tx[1] = 0xFF;

    rf24_spi_begin();

    const HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2, 10U);

    RF24_CSN_HIGH();
    if (st != HAL_OK)
        (void)Fault_Hal(FAULT_SPI1, st, HAL_SPI_GetError(&hspi1));

    return rx[1];
}
static void writeReg(uint8_t reg,uint8_t val)
{
    rf24_spi_begin();

    spi(CMD_W_REGISTER | reg);
    spi(val);

    RF24_CSN_HIGH();
}

static void writeBuf(uint8_t reg,uint8_t *buf,uint8_t len)
{
    rf24_spi_begin();

    spi(CMD_W_REGISTER | reg);

    const HAL_StatusTypeDef st = HAL_SPI_Transmit(&hspi1, buf, len, 10U);

    RF24_CSN_HIGH();
    if (st != HAL_OK)
        (void)Fault_Hal(FAULT_SPI1, st, HAL_SPI_GetError(&hspi1));
}

/* ============================================================
 *                          PAYLOAD
 * ============================================================ */
static void readPayload(uint8_t *buf,uint8_t len)
{
    rf24_spi_begin();

    spi(CMD_R_RX_PAYLOAD);

    const HAL_StatusTypeDef st = HAL_SPI_Receive(&hspi1, buf, len, 10U);

    RF24_CSN_HIGH();
    if (st != HAL_OK)
        (void)Fault_Hal(FAULT_SPI1, st, HAL_SPI_GetError(&hspi1));
}

static void flushTX()
{
    rf24_spi_begin();

    spi(CMD_FLUSH_TX);

    RF24_CSN_HIGH();
}
static void flushRX()
{
    rf24_spi_begin();

    spi(CMD_FLUSH_RX);

    RF24_CSN_HIGH();
}
static void writeCmd(uint8_t cmd,uint8_t val)
{
    rf24_spi_begin();

    spi(cmd);
    spi(val);

    RF24_CSN_HIGH();
}

uint8_t readPayloadWidth()
{
    uint8_t w;

    rf24_spi_begin();
    spi(CMD_R_RX_PL_WID);
    w = spi(0xFF);
    RF24_CSN_HIGH();

    return w;
}
/* ============================================================
 *                            INIT
 * ============================================================ */

static DrvStatus_t rf24_check_reg(uint8_t reg, uint8_t expect)
{
    const uint8_t val = readReg(reg);
    if (val == expect)
        return DRV_OK;
    Fault_Report(FAULT_SPI1, DRV_ERR_DATA, FAULT_DET_RF_READBACK | ((uint32_t)reg << 8) | val);
    return DRV_ERR_DATA;
}

DrvStatus_t NRF24_Init(void)
{
    RF24_CE_LOW();
    flushTX();
    flushRX();
    writeReg(REG_STATUS,0x70);
    writeReg(REG_CONFIG,0x00);
    HAL_Delay(5);

    writeCmd(0x50,0x73);

    writeReg(0x1D,0x06);
    writeReg(0x1C,0x01);
    uint8_t addr[5]={'D','R','O','N','E'};

    writeBuf(REG_TX_ADDR,addr,5);
    writeBuf(REG_RX_ADDR_P0,addr,5);

    writeReg(REG_EN_AA,0x01);

    writeReg(REG_EN_RXADDR,0x01);

    writeReg(REG_SETUP_AW,0x03);

    writeReg(REG_RF_CH,0);

    writeReg(REG_RF_SETUP,0x0E);

    writeReg(REG_RX_PW_P0,32);

    writeReg(REG_SETUP_RETR,0x1F);

    writeReg(REG_STATUS,0x70);

    writeReg(REG_CONFIG,0x0E);

    HAL_Delay(5);

    flushTX();

    DrvStatus_t st = rf24_check_reg(REG_CONFIG, 0x0EU);
    if (st == DRV_OK)
        st = rf24_check_reg(REG_SETUP_AW, 0x03U);
    if (st == DRV_OK)
        st = rf24_check_reg(REG_RX_PW_P0, 32U);
    return st;
}
static void pidAssemblerReset(void);

DrvStatus_t NRF24_ResetLink(void)
{
    RF24_CE_LOW();
    flushTX();
    flushRX();
    writeReg(REG_STATUS, STATUS_RX_DR | STATUS_TX_DS | STATUS_MAX_RT);
    writeReg(REG_CONFIG, 0x0E);
    sending = 0U;
    g_rf24_tx_started_at_ms = HAL_GetTick();
    pidAssemblerReset();
    return rf24_check_reg(REG_CONFIG, 0x0EU);
}

void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000);

    while ((DWT->CYCCNT - start) < ticks);
}
void NRF24_BindControlSystem(ControlSystem_t *sys)
{
    g_rf24_sys = sys;
}

static uint16_t pidExpectedLengthFromId(uint16_t id)
{
    if (id == RX_PID_RATE_ANGLE_ID)
    {
        return sizeof(RxPidRateAngle_t);
    }

    if (id == RX_PID_POS_VEL_ID)
    {
        return sizeof(RxPidPosVel_t);
    }

    if (id == RX_RESET_SENSORS_ID)
    {
        return sizeof(RxResetSensors_t);
    }

    return 0;
}

static void pidAssemblerReset(void)
{
    g_pid_rx.active = 0;
    g_pid_rx.id = 0;
    g_pid_rx.expected_len = 0;
    g_pid_rx.received_len = 0;
}

static bool pidAssemblerPush(const uint8_t *payload, uint8_t len, uint8_t *out_buf, uint16_t *out_len)
{
    if ((payload == NULL) || (len == 0) || (out_buf == NULL) || (out_len == NULL))
    {
        return false;
    }

    if ((len >= 2) && (!g_pid_rx.active))
    {
        uint16_t id = (uint16_t)payload[0] | ((uint16_t)payload[1] << 8);
        uint16_t expected = pidExpectedLengthFromId(id);
        uint16_t copy_len;

        if (expected == 0)
        {
            return false;
        }

        copy_len = (len > expected) ? expected : len;

        g_pid_rx.active = 1;
        g_pid_rx.id = id;
        g_pid_rx.expected_len = expected;
        g_pid_rx.received_len = copy_len;
        memcpy(g_pid_rx.buffer, payload, copy_len);

        if (g_pid_rx.received_len == g_pid_rx.expected_len)
        {
            memcpy(out_buf, g_pid_rx.buffer, g_pid_rx.expected_len);
            *out_len = g_pid_rx.expected_len;
            pidAssemblerReset();
            return true;
        }

        return false;
    }

    if (!g_pid_rx.active)
    {
        return false;
    }

    {
        uint16_t remaining = (uint16_t)(g_pid_rx.expected_len - g_pid_rx.received_len);
        uint16_t copy_len = (len > remaining) ? remaining : len;

        memcpy(&g_pid_rx.buffer[g_pid_rx.received_len], payload, copy_len);
        g_pid_rx.received_len += copy_len;
    }

    if (g_pid_rx.received_len == g_pid_rx.expected_len)
    {
        memcpy(out_buf, g_pid_rx.buffer, g_pid_rx.expected_len);
        *out_len = g_pid_rx.expected_len;
        pidAssemblerReset();
        return true;
    }

    return false;
}

/* ============================================================
 *                    BLOCK PROFILE FRAME
 * ============================================================ */
typedef struct __attribute__((packed))
{
    Packet1_t     p1;
    TbContainer_t c[TB_CONTAINERS];
} BlockFrame96_t;

_Static_assert(sizeof(BlockFrame96_t) == 96, "Block frame size error");

static void buildBlockFrame(BlockFrame96_t *frame, uint16_t seq)
{
    memset(&frame->p1, 0, sizeof(frame->p1));
    TelemPkt_BuildState(&frame->p1, g_rf24_sys, seq);
    TelemBlocks_Pack(frame->c, seq, g_rf24_sys);
}

DrvStatus_t NRF24_Send(void)
{
    if (sending || ((readReg(REG_FIFO_STATUS) & FIFO_RX_EMPTY) == 0U))
    {
        NRF24_IRQHandler();
    }

    if (sending)
    {
        if ((HAL_GetTick() - g_rf24_tx_started_at_ms) >= RF24_TX_STUCK_TIMEOUT_MS)
        {
            Fault_Report(FAULT_RF_TX_STUCK, DRV_ERR_TIMEOUT, HAL_GetTick() - g_rf24_tx_started_at_ms);
            RF24_CE_LOW();
            flushTX();
            writeReg(REG_STATUS, STATUS_RX_DR | STATUS_TX_DS | STATUS_MAX_RT);
            sending = 0U;
        }
        else
        {
            return DRV_ERR_BUSY;
        }
    }

    union {
        TelemetryFrame96_t normal;
        DebugFrame96_t     debug;
        BlockFrame96_t     blocks;
    } frame;
    if (TelemBlocks_Profile() == TB_PROFILE_BLOCKS)
        buildBlockFrame(&frame.blocks, sequence++);
    else if (FlightMode_Get() == SYSTEM_MODE_DEBUG)
        TelemPkt_BuildDebugFrame(&frame.debug, g_rf24_sys, sequence++);
    else
        TelemPkt_BuildLegacyFrame(&frame.normal, g_rf24_sys, sequence++);
    uint8_t *msg = (uint8_t *)&frame;

    RF24_CE_LOW();
    flushTX();
    writeReg(REG_STATUS, STATUS_RX_DR | STATUS_TX_DS | STATUS_MAX_RT);

    for (uint8_t p = 0U; p < RF24_DMA_PARTS; p++)
    {
        g_rf24_tx_buf[p][0] = CMD_W_TX_PAYLOAD;
        memcpy(&g_rf24_tx_buf[p][1], &msg[p * 32U], 32U);
    }

    g_rf24_tx_started_at_ms = HAL_GetTick();
    g_tx_t0_cyc = DWT->CYCCNT;
    g_tx_last_start_cyc = g_tx_t0_cyc;
    sending = 1;
    return rf24_dma_start(0U);
}

void NRF24_IRQHandler(void)
{
    uint8_t status = readReg(REG_STATUS);

    if (status & STATUS_MAX_RT)
    {
        if (g_rf_max_rt_count < 0xFFFFU)
            g_rf_max_rt_count++;
        Fault_Report(FAULT_RF_MAX_RT, DRV_ERR_NACK, g_rf_max_rt_count);
        writeReg(REG_STATUS, STATUS_MAX_RT);
        flushTX();
        RF24_CE_LOW();
        sending = 0;
        return;
    }

    if ((status & (STATUS_RX_DR | STATUS_TX_DS)) ||
        ((readReg(REG_FIFO_STATUS) & FIFO_RX_EMPTY) == 0U))
    {
        while ((readReg(REG_FIFO_STATUS) & FIFO_RX_EMPTY) == 0)
        {
            uint8_t len = readPayloadWidth();
            if (len == 0 || len > 32)
            {
                flushRX();
                break;
            }

            uint8_t buf[32] = {0};
            readPayload(buf, len);

            if (len == sizeof(AckPayload_t))
            {
                continue;
            }

            bool push = false;
            if (len == RF24_CMD_CHUNK0_LEN)
            {
                pidAssemblerReset();
                uint16_t payload_id = (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
                push = (pidExpectedLengthFromId(payload_id) != 0U);
            }
            else if (len == RF24_CMD_CHUNK1_LEN)
            {
                push = (g_pid_rx.active != 0U) &&
                       (g_pid_rx.received_len == RF24_CMD_CHUNK0_LEN);
                if (!push)
                {
                    pidAssemblerReset();
                }
            }
            else
            {
                pidAssemblerReset();
            }

            if (push)
            {
                uint16_t full_len = 0;
                uint8_t full_buf[sizeof(RxPidRateAngle_t)] = {0};

                if (pidAssemblerPush(buf, len, full_buf, &full_len))
                {
                    if (g_rf24_sys != NULL)
                    {
                        (void)NRF24_ApplyRxCommand(g_rf24_sys, full_buf, full_len);
                    }
                }
            }
        }

        writeReg(REG_STATUS, STATUS_RX_DR | STATUS_TX_DS);
    }

    if (sending && (readReg(REG_FIFO_STATUS) & FIFO_STATUS_TX_EMPTY))
    {
        RF24_CE_LOW();
        sending = 0;
        rf24_tx_done();
    }
}

void NRF24_ChainSend(void)
{
#if RF24_CHAIN_SEND
    if (sending != 0U)
        return;
    const uint32_t min_cyc = RF24_SEND_MIN_PERIOD_US * (SystemCoreClock / 1000000U);
    if ((DWT->CYCCNT - g_tx_last_start_cyc) < min_cyc)
        return;
    (void)NRF24_Send();
#endif
}