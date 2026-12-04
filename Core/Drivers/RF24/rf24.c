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
#include "1_Estimation/ins_app.h"
#include "Receiver/receiver.h"
#include <string.h>
#include <stddef.h>
#include <math.h>
extern SPI_HandleTypeDef hspi1;

static ControlSystem_t *g_rf24_sys = NULL;
static PidRxAssembler_t g_pid_rx = {0};
static uint8_t g_last_pid_code = 0;
static uint16_t g_last_pid_seq16 = 0;
static uint8_t g_rate_angle_pid_received = 0U;
static uint16_t g_rf_max_rt_count = 0U;

static uint16_t u32_to_u16_sat(uint32_t v)
{
    return (uint16_t)((v > 65535U) ? 65535U : v);
}

static uint16_t f32_to_u16_sat(float v)
{
    if (!(v > 0.0f))
        return 0U;
    return (uint16_t)((v > 65535.0f) ? 65535.0f : v + 0.5f);
}

uint8_t NRF24_IsRateAnglePidReceived(void)
{
    return g_rate_angle_pid_received;
}

volatile uint8_t sending = 0;
uint16_t sequence = 0;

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

    writeReg(REG_SETUP_RETR,0xff);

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
/* ============================================================
 *                            SEND
 * ============================================================ */

static int16_t f32_to_i16(float v, float scale)
{
    float s = v * scale;
    if (s > 32767.0f) { s = 32767.0f; }
    if (s < -32768.0f) { s = -32768.0f; }
    return (int16_t)s;
}

static uint8_t f32_to_u8_weight(float w)
{
    float s = w * TELEM_CF_WEIGHT_SCALE + 0.5f;
    if (s > 255.0f) { s = 255.0f; }
    if (!(s > 0.0f)) { s = 0.0f; }
    return (uint8_t)s;
}

void NRF24_BindControlSystem(ControlSystem_t *sys)
{
    g_rf24_sys = sys;
}

static void applyPid3(PID_t *x, PID_t *y, PID_t *z, const int16_t gains[3][3])
{
    x->kp = (float)gains[0][0] / PID_RX_SCALE;
    x->ki = (float)gains[0][1] / PID_RX_SCALE;
    x->kd = (float)gains[0][2] / PID_RX_SCALE;

    y->kp = (float)gains[1][0] / PID_RX_SCALE;
    y->ki = (float)gains[1][1] / PID_RX_SCALE;
    y->kd = (float)gains[1][2] / PID_RX_SCALE;

    z->kp = (float)gains[2][0] / PID_RX_SCALE;
    z->ki = (float)gains[2][1] / PID_RX_SCALE;
    z->kd = (float)gains[2][2] / PID_RX_SCALE;
}

bool NRF24_ApplyRxCommand(ControlSystem_t *sys, const uint8_t *payload, uint16_t length)
{
    if ((sys == NULL) || (payload == NULL) || (length < 2))
    {
        return false;
    }

    uint16_t id = (uint16_t)payload[0] | ((uint16_t)payload[1] << 8);

    if ((id == RX_RESET_SENSORS_ID) && (length == sizeof(RxResetSensors_t)))
    {
        RxResetSensors_t pkt;
        memcpy(&pkt, payload, sizeof(pkt));
        if (pkt.id != RX_RESET_SENSORS_ID)
        {
            return false;
        }

        if (pkt.values[0] == (int16_t)RX_ACCEL_OFFSET_MAGIC)
        {
            float offset[3];
            for (uint8_t axis = 0U; axis < 3U; axis++)
            {
                offset[axis] = (float)pkt.values[1U + axis] / ACCEL_OFFSET_RX_SCALE;
            }
            const float deg2rad = (float)M_PI / 180.0f;
            Calibration_ApplyAccelOffset(
                sys, offset,
                (float)pkt.values[4] / ACCEL_TRIM_RX_SCALE * deg2rad,
                (float)pkt.values[5] / ACCEL_TRIM_RX_SCALE * deg2rad,
                (uint8_t)((((uint16_t)pkt.values[6]) & RX_ACCEL_FLAG_CAPTURE_TRIM) != 0U));
            AccelOffset_MarkValid();
            g_last_pid_code = 6U;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return true;
        }

        if (pkt.values[0] == (int16_t)RX_FLIGHT_TUNING_MAGIC)
        {
            FlightTuning_t tuning;
            tuning.pid_enable_ratio    = (float)pkt.values[1] / 1000.0f;
            tuning.landed_ratio        = (float)pkt.values[2] / 1000.0f;
            tuning.ground_return_ratio = (float)pkt.values[3] / 1000.0f;
            tuning.airborne_confirm_ms = (uint16_t)((pkt.values[4] > 0) ? pkt.values[4] : 0);
            tuning.tilt_comp_max       = (float)pkt.values[5] / 1000.0f;
            tuning.max_tilt_rad        = (float)pkt.values[6] / 100.0f * (float)M_PI / 180.0f;
            (void)FlightParams_Set(&tuning);
            g_last_pid_code = 7U;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return true;
        }

        if (pkt.values[0] == (int16_t)RX_FILTER_TUNING_MAGIC)
        {
            FilterTuning_t tuning = *FilterParams_Get();
            if ((uint16_t)pkt.values[6] == FILTER_EXT_MARKER)
            {
                const float deg = (float)M_PI / 180.0f;
                const uint16_t ext_flags = (uint16_t)pkt.values[15];
                tuning.norm_sigma_m_s2     = (float)pkt.values[7] / 1000.0f;
                tuning.rate_sigma_rad_s    = (float)pkt.values[8] / 10.0f * deg;
                tuning.angle_sigma_rad     = (float)pkt.values[9] / 100.0f * deg;
                tuning.flight_thrust_ratio = (float)pkt.values[10] / 1000.0f;
                tuning.settle_alpha        = (float)pkt.values[11] / 10000.0f;
                tuning.settle_done_err_rad = (float)pkt.values[12] / 100.0f * deg;
                tuning.settle_done_ticks   = (uint16_t)(((uint32_t)(uint16_t)pkt.values[13] *
                                                         ACCEL_UPDATE_HZ) / 1000U);
                tuning.settle_max_ticks    = (uint16_t)(((uint32_t)(uint16_t)pkt.values[14] *
                                                         ACCEL_UPDATE_HZ) / 1000U);
                tuning.bias_enable          = ((ext_flags & FILTER_EXT_FLAG_BIAS_ENABLE) != 0U) ? 1U : 0U;
                tuning.bias_learn_in_flight = ((ext_flags & FILTER_EXT_FLAG_BIAS_IN_FLIGHT) != 0U) ? 1U : 0U;
                tuning.thrust_az_comp       = ((ext_flags & FILTER_EXT_FLAG_THRUST_AZ_COMP) != 0U) ? 1U : 0U;
                tuning.temp_comp            = ((ext_flags & FILTER_EXT_FLAG_TEMP_COMP) != 0U) ? 1U : 0U;
                tuning.bias_ki_gain        = (float)pkt.values[16] / 1000.0f;
                tuning.angle_deadband_rad  = (float)pkt.values[17] / 100.0f * deg;
            }
            tuning.gyro_cutoff_hz  = (float)pkt.values[1] / FILTER_CUTOFF_RX_SCALE;
            tuning.accel_cutoff_hz = (float)pkt.values[2] / FILTER_CUTOFF_RX_SCALE;
            tuning.cf_alpha_ground = 1.0f - (float)(uint16_t)pkt.values[3] / FILTER_ALPHA_RX_SCALE;
            tuning.cf_alpha_flight = 1.0f - (float)(uint16_t)pkt.values[4] / FILTER_ALPHA_RX_SCALE;
            tuning.accel_in_flight =
                ((((uint16_t)pkt.values[5]) & FILTER_FLAG_ACCEL_IN_FLIGHT) != 0U) ? 1U : 0U;
            (void)FilterParams_Set(sys, &tuning);
            g_last_pid_code = FILTER_TUNING_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return true;
        }

        if (pkt.values[0] == (int16_t)RX_KF_MAGIC)
        {
            const uint32_t bits = (uint32_t)(uint16_t)pkt.values[1] |
                                  ((uint32_t)(uint16_t)pkt.values[2] << 16);
            float kf;
            memcpy(&kf, &bits, sizeof(kf));
            if (!Mixer_SetKF(kf))
            {
                return false;
            }
            g_last_pid_code = KF_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return true;
        }

        if (pkt.values[0] == (int16_t)RX_TORQUE_FF_MAGIC)
        {
            if (!Command_SetTorqueFF((float)pkt.values[1] / TORQUE_FF_RX_SCALE,
                                        (float)pkt.values[2] / TORQUE_FF_RX_SCALE))
            {
                return false;
            }
            g_last_pid_code = TORQUE_FF_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return true;
        }

        if (pkt.values[0] == (int16_t)RX_GPS_CONFIG_MAGIC)
        {
            const uint16_t flags = (uint16_t)pkt.values[10];
            const uint8_t want_rx = (uint8_t)((flags & GPS_CFG_FLAG_RECEIVER) != 0U);
            GpsNavConfig_t nc;
            GPS_RxConfig_t rc;
            nc.min_sv       = (uint8_t)(((pkt.values[6] >= 0) && (pkt.values[6] <= 255)) ? pkt.values[6] : 0);
            nc.hacc_on_m    = (float)pkt.values[7] / 100.0f;
            nc.hacc_off_m   = (float)pkt.values[8] / 100.0f;
            nc.sacc_max_m_s = (float)pkt.values[9] / 100.0f;
            nc.from_pc      = 1U;
            rc.meas_period_ms = (uint16_t)((pkt.values[1] > 0) ? pkt.values[1] : 0);
            rc.gnss_mask      = (uint8_t)(((uint16_t)pkt.values[2] <= 0xFFU) ? pkt.values[2] : 0xFF);
            rc.dynmodel       = (uint8_t)(((pkt.values[3] >= 0) && (pkt.values[3] <= 255)) ? pkt.values[3] : 255);
            rc.min_elev_deg   = (int8_t)(((pkt.values[4] >= -90) && (pkt.values[4] <= 90)) ? pkt.values[4] : 127);
            rc.min_cno_dbhz   = (uint8_t)(((pkt.values[5] >= 0) && (pkt.values[5] <= 255)) ? pkt.values[5] : 255);

            if ((want_rx != 0U) && (FlightMode_Get() != SYSTEM_MODE_SAFETY))
            {
                g_last_pid_code = GPS_CONFIG_REJECT_ACK_CODE;
                g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
                return false;
            }
            if ((want_rx != 0U) && (GPS_ConfigIsValid(&rc) == 0U))
            {
                return false;
            }
            if (GpsNav_SetConfig(&nc) == 0U)
            {
                return false;
            }
            if (want_rx != 0U)
            {
                (void)GPS_RequestConfig(&rc);
            }
            g_last_pid_code = GPS_CONFIG_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return true;
        }

        if (pkt.values[0] == (int16_t)RX_MOTOR_MAP_MAGIC)
        {
            const SystemMode_t m = FlightMode_Get();
            uint8_t map[MOTOR_IDX_COUNT];
            for (uint8_t i = 0U; i < MOTOR_IDX_COUNT; i++)
            {
                const int16_t v = pkt.values[1U + i];
                map[i] = (uint8_t)(((v >= 1) && (v <= 4)) ? v : 0);
            }
            const uint8_t ok = (uint8_t)(((m == SYSTEM_MODE_SAFETY) || (m == SYSTEM_MODE_TEST)) &&
                                         (PWM_SetMotorMap(map) != 0U));
            g_last_pid_code = (ok != 0U) ? MOTOR_MAP_ACK_CODE : MOTOR_CMD_REJECT_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return (ok != 0U);
        }

        if (pkt.values[0] == (int16_t)RX_DEBUG_MOTOR_MAGIC)
        {
            float duty[4];
            for (uint8_t i = 0U; i < 4U; i++)
            {
                duty[i] = (float)pkt.values[1U + i] / DEBUG_MOTOR_RX_SCALE;
            }
            const uint8_t ok = (uint8_t)((FlightMode_Get() == SYSTEM_MODE_DEBUG) &&
                                         (DebugMode_Command(duty, HAL_GetTick()) != 0U));
            g_last_pid_code = (ok != 0U) ? DEBUG_MOTOR_ACK_CODE : MOTOR_CMD_REJECT_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return (ok != 0U);
        }

        if (pkt.values[0] == (int16_t)RX_FILTER_BYPASS_MAGIC)
        {
            const SystemMode_t m = FlightMode_Get();
            const uint8_t ok = (uint8_t)((m == SYSTEM_MODE_SAFETY) || (m == SYSTEM_MODE_SAFETY1) ||
                                         (m == SYSTEM_MODE_DEBUG));
            if (ok != 0U)
                Prefilter_SetBypass((uint8_t)pkt.values[1]);
            g_last_pid_code = (ok != 0U) ? FILTER_BYPASS_ACK_CODE : FILTER_BYPASS_REJECT_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return (ok != 0U);
        }

        if (pkt.values[0] == (int16_t)RX_MAG_CAL_MAGIC)
        {
            const SystemMode_t m = FlightMode_Get();
            uint8_t ok = (uint8_t)(m == SYSTEM_MODE_DEBUG);
            if (ok != 0U)
            {
                if (((uint16_t)pkt.values[1U + MAG_CAL_N_VALUES] & RX_MAG_CAL_FLAG_DEFAULT) != 0U)
                {
                    IMU_MagCalDefault();
                }
                else
                {
                    int16_t q[MAG_CAL_N_VALUES];
                    memcpy(q, (const uint8_t *)&pkt + offsetof(RxResetSensors_t, values) + sizeof(int16_t),
                           sizeof(q));
                    ok = IMU_MagCalSet(q);
                }
            }
            g_last_pid_code = (ok != 0U) ? MAG_CAL_ACK_CODE : MAG_CAL_REJECT_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return (ok != 0U);
        }

        if (pkt.values[0] == (int16_t)RX_FAULT_CLEAR_MAGIC)
        {
            const uint32_t mask = (uint32_t)(uint16_t)pkt.values[1] |
                                  ((uint32_t)(uint16_t)pkt.values[2] << 16);
            Fault_Clear(mask);
            g_last_pid_code = FAULT_CLEAR_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return true;
        }

        if (pkt.values[0] == (int16_t)RX_ARM_PERMIT_MAGIC)
        {
            const uint8_t ok = ArmCheck_Grant();
            g_last_pid_code = (ok != 0U) ? ARM_PERMIT_ACK_CODE : ARM_PERMIT_REJECT_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return (ok != 0U);
        }

        if (pkt.values[0] == (int16_t)RX_POS_HOLD_MAGIC)
        {
            g_last_pid_code = POS_HOLD_REJECT_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return false;
        }

        if (pkt.values[0] == (int16_t)RX_INS_CFG_MAGIC)
        {
            const SystemMode_t m = FlightMode_Get();
            uint8_t ok = (uint8_t)((m == SYSTEM_MODE_SAFETY) || (m == SYSTEM_MODE_SAFETY1) ||
                                   (m == SYSTEM_MODE_DEBUG));
            if (ok != 0U)
                ok = InsApp_Command((uint16_t)pkt.values[1], (uint16_t)pkt.values[2]);
            g_last_pid_code = (ok != 0U) ? INS_CFG_ACK_CODE : INS_CFG_REJECT_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return (ok != 0U);
        }

        if (pkt.values[0] == (int16_t)RX_TELEM_VARS_MAGIC)
        {
            int16_t vals[18];
            memcpy(vals, (const uint8_t *)&pkt + offsetof(RxResetSensors_t, values), sizeof(vals));
            const uint8_t ok = TelemVars_Command(vals, (uint8_t)(sizeof(vals) / sizeof(vals[0])));
            g_last_pid_code = (ok != 0U) ? TELEM_VARS_ACK_CODE : TELEM_VARS_REJECT_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return (ok != 0U);
        }

        if (pkt.values[0] == (int16_t)RX_TELEM_CFG_MAGIC)
        {
            const uint16_t fn = (uint16_t)pkt.values[2];
            int16_t vals[3U * TB_ENTRIES_PER_CMD];
            memcpy(vals, (const uint8_t *)&pkt + offsetof(RxResetSensors_t, values) + 3U * sizeof(int16_t),
                   sizeof(vals));
            const uint8_t ok = (uint8_t)((pkt.values[1] >= 0) &&
                                         (TelemBlocks_ConfigChunk((uint8_t)pkt.values[1], (uint8_t)(fn >> 8),
                                                                  (uint8_t)(fn & 0xFFU), vals) != 0U));
            g_last_pid_code = (ok != 0U) ? TELEM_CFG_ACK_CODE : TELEM_CFG_REJECT_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return (ok != 0U);
        }

        if (pkt.values[0] == (int16_t)RX_MOTOR_TEST_MAGIC)
        {
            const float duty = (float)pkt.values[3] / 1000.0f;
            const uint16_t duration_ms = (uint16_t)((pkt.values[4] > 0) ? pkt.values[4] : 0);
            const uint8_t is_stop = (uint8_t)((duty <= 0.0f) || (duration_ms == 0U));
            uint8_t ok;
            if (is_stop != 0U)
            {
                PWM_MotorTest_Stop();
                ok = 1U;
            }
            else
            {
                ok = (uint8_t)((FlightMode_Get() == SYSTEM_MODE_TEST) &&
                               (pkt.values[2] >= 0) && (pkt.values[2] < (int16_t)MOTOR_IDX_COUNT) &&
                               (PWM_MotorTest_Start((MotorTestTarget_t)pkt.values[1],
                                                    (uint8_t)pkt.values[2], duty,
                                                    duration_ms, HAL_GetTick()) != 0U));
            }
            g_last_pid_code = (ok != 0U) ? MOTOR_TEST_ACK_CODE : MOTOR_CMD_REJECT_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return (ok != 0U);
        }

        if (pkt.values[0] != (int16_t)RX_RESET_SENSORS_MAGIC)
        {
            return false;
        }
        for (uint8_t i = 1U; i < 18U; i++)
        {
            if (pkt.values[i] != 0)
            {
                return false;
            }
        }
        {
            #define RESET_DEDUP_MS 4000U
            static uint8_t have_reset_seq = 0U;
            static uint16_t last_reset_seq16 = 0U;
            static uint32_t last_reset_ms = 0U;
            const uint16_t seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            const uint32_t now_ms = HAL_GetTick();
            g_last_pid_code = RESET_SENSORS_ACK_CODE;
            g_last_pid_seq16 = seq16;
            if ((have_reset_seq != 0U) && (seq16 == last_reset_seq16) &&
                ((now_ms - last_reset_ms) < RESET_DEDUP_MS))
            {
                return true;
            }
            have_reset_seq = 1U;
            last_reset_seq16 = seq16;
            last_reset_ms = now_ms;
        }
        Scheduler_RequestSensorReset(RESET_SOURCE_PC);
        return true;
    }

    if ((id == RX_PID_RATE_ANGLE_ID) && (length == sizeof(RxPidRateAngle_t)))
    {
        RxPidRateAngle_t pkt;
        int16_t rate_gains[3][3];
        int16_t angle_gains[3][3];
        memcpy(&pkt, payload, sizeof(pkt));
        memcpy(rate_gains, pkt.rate, sizeof(rate_gains));
        memcpy(angle_gains, pkt.angle, sizeof(angle_gains));

        applyPid3(&sys->rate_ctrl.p, &sys->rate_ctrl.q, &sys->rate_ctrl.r, rate_gains);
        applyPid3(&sys->angle_ctrl.roll, &sys->angle_ctrl.pitch, &sys->angle_ctrl.yaw, angle_gains);

        g_rate_angle_pid_received = 1U;
        g_last_pid_code = 1;
        g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);

        return true;
    }

    if ((id == RX_PID_POS_VEL_ID) && (length == sizeof(RxPidPosVel_t)))
    {
        RxPidPosVel_t pkt;
        int16_t pos_gains[3][3];
        int16_t vel_gains[3][3];
        memcpy(&pkt, payload, sizeof(pkt));
        memcpy(pos_gains, pkt.position, sizeof(pos_gains));
        memcpy(vel_gains, pkt.velocity, sizeof(vel_gains));

        applyPid3(&sys->position_ctrl.x, &sys->position_ctrl.y, &sys->position_ctrl.z, pos_gains);
        applyPid3(&sys->velocity_ctrl.vx, &sys->velocity_ctrl.vy, &sys->velocity_ctrl.vz, vel_gains);

        g_last_pid_code = 2;
        g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);

        return true;
    }

    return false;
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

static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static uint32_t clamp_u32(uint32_t v, uint32_t hi)
{
    return (v > hi) ? hi : v;
}

static uint16_t build_status_flags(const ControlSystem_t *sys)
{
    return (uint16_t)((AccelOffset_IsValid() ? TELEM_STATUS_ACCEL_OFFSET_VALID : 0U) |
                      (GroundDetector_IsOnGround() ? TELEM_STATUS_ON_GROUND : 0U) |
                      (FlightParams_Received() ? TELEM_STATUS_FLIGHT_TUNING_SET : 0U) |
                      (FilterParams_Received() ? TELEM_STATUS_FILTER_TUNING_SET : 0U) |
                      (Mixer_KFReceived() ? TELEM_STATUS_KF_SET : 0U) |
                      (FilterParams_Get()->accel_in_flight
                           ? TELEM_STATUS_ACCEL_IN_FLIGHT : 0U) |
                      ((sys && (sys->reset_calib.angle_active || sys->reset_calib.rate_active))
                           ? TELEM_STATUS_CALIBRATING : 0U) |
                      (BatteryMonitor_IsLow() ? TELEM_STATUS_VBAT_LOW : 0U) |
                      Scheduler_ResetStatusBits());
}

static void build_state(Packet1_t *p, const ControlSystem_t *sys, uint16_t seq)
{
    p->id = TELEM_ID_STATE;
    p->sequence = seq;
    p->status_flags = build_status_flags(sys);
    p->ack_code = g_last_pid_code;
    p->ack_seq16 = g_last_pid_seq16;
    p->mode = (uint8_t)FlightMode_Get();
    p->drone_tick_ms = (uint16_t)(HAL_GetTick() & 0xFFFFU);
    p->imu_gap_count = (uint8_t)(Scheduler_GetImuGapCount() & 0xFFU);
    if (sys == NULL)
        return;

    {
        const float mv = sys->sensor.battery * 1000.0f + 0.5f;
        p->battery_mv = (uint16_t)((mv > 65535.0f) ? 65535.0f : ((mv < 0.0f) ? 0.0f : mv));
    }
    p->euler_x = f32_to_i16(sys->state.euler.x, TELEM_SCALE);
    p->euler_y = f32_to_i16(sys->state.euler.y, TELEM_SCALE);
    p->euler_z = f32_to_i16(sys->state.euler.z, TELEM_SCALE);
    p->omega_x = f32_to_i16(sys->state.omega_body.x, TELEM_SCALE);
    p->omega_y = f32_to_i16(sys->state.omega_body.y, TELEM_SCALE);
    p->omega_z = f32_to_i16(sys->state.omega_body.z, TELEM_SCALE);
    p->accel_body_x = f32_to_i16(sys->state.accel_body.x, TELEM_SCALE);
    p->accel_body_y = f32_to_i16(sys->state.accel_body.y, TELEM_SCALE);
    p->accel_body_z = f32_to_i16(sys->state.accel_body.z, TELEM_SCALE);
}

static void build_control(Packet2_t *p, const ControlSystem_t *sys, uint16_t seq)
{
    p->id = TELEM_ID_CONTROL;
    p->sequence = seq;
    p->tof_sample_sequence = tof_sample_sequence;
    if (sys == NULL)
        return;

    p->thrust_sp = f32_to_i16(sys->signals.thrust_sp, TELEM_THRUST_SCALE);
    p->angle_sp_roll = f32_to_i16(sys->signals.angle_sp.roll, TELEM_SCALE);
    p->angle_sp_pitch = f32_to_i16(sys->signals.angle_sp.pitch, TELEM_SCALE);
    p->rate_sp_p = f32_to_i16(sys->signals.rate_sp.p, TELEM_SCALE);
    p->rate_sp_q = f32_to_i16(sys->signals.rate_sp.q, TELEM_SCALE);
    p->rate_sp_r = f32_to_i16(sys->signals.rate_sp.r, TELEM_SCALE);
    p->tau_x = f32_to_i16(sys->signals.torque_pid.tau_x, TELEM_SCALE);
    p->tau_y = f32_to_i16(sys->signals.torque_pid.tau_y, TELEM_SCALE);
    p->tau_z = f32_to_i16(sys->signals.torque_pid.tau_z, TELEM_SCALE);
    p->distance = (int16_t)sys->sensor.distance;
    p->baro_alt = sys->state.baro_altitude;
    p->imu_temp = f32_to_i16(sys->sensor.imu.temp_c, TELEM_TEMP_SCALE);
}

static void build_gps(Packet3_t *p, const ControlSystem_t *sys, uint16_t seq)
{
    p->id = TELEM_ID_GPS;
    p->sequence = seq;
    if (sys == NULL)
        return;

    const GPS_Data_t *g = &sys->sensor.gps;
    p->lat_e7 = g->lat_e7;
    p->lon_e7 = g->lon_e7;
    p->hmsl_mm = g->hmsl_mm;
    p->vel_n_mm_s = (int16_t)clamp_i32(g->vel_n_mm_s, -32768, 32767);
    p->vel_e_mm_s = (int16_t)clamp_i32(g->vel_e_mm_s, -32768, 32767);
    p->vel_d_mm_s = (int16_t)clamp_i32(g->vel_d_mm_s, -32768, 32767);
    p->h_acc_cm = (uint16_t)clamp_u32((g->h_acc_mm + 5U) / 10U, 65535U);
    p->v_acc_cm = (uint16_t)clamp_u32((g->v_acc_mm + 5U) / 10U, 65535U);
    p->s_acc_mm_s = (uint16_t)clamp_u32(g->s_acc_mm_s, 65535U);
    p->pdop_x100 = g->pdop_x100;
    p->num_sv = g->num_sv;
    p->fix = (uint8_t)((g->fix_type & TELEM_GPS_FIX_TYPE_MASK) |
                       (g->fix_ok ? TELEM_GPS_FIX_OK : 0U) |
                       (g->llh_valid ? TELEM_GPS_LLH_VALID : 0U));
    p->update_count = (uint8_t)(g->update_count & 0xFFU);
}

static uint16_t cov_to_sigma_milli(float var)
{
    if (!(var >= 0.0f))
        return TELEM_GPSD_SIGMA_INVALID;
    const float s = sqrtf(var) * 1000.0f + 0.5f;
    return (s >= 65534.0f) ? 65534U : (uint16_t)s;
}

static void build_gps_debug(Packet7_t *p, const ControlSystem_t *sys, uint16_t seq)
{
    p->id = TELEM_ID_GPS_DEBUG;
    p->sequence = seq;
    if (sys == NULL)
        return;

    const GPS_Data_t *g = &sys->sensor.gps;
    const GPS_Stats_t *st = GPS_GetStats();
    const uint32_t now = HAL_GetTick();

    p->itow_ms = g->itow_ms;
    p->pvt_age_ms = (g->update_count == 0U) ? 65535U
                    : (uint16_t)clamp_u32(now - g->rx_tick, 65535U);

    uint8_t flags = 0U;
    if ((g->cov_update_count != 0U) && (g->pos_cov_valid != 0U))
    {
        flags |= TELEM_GPSD_POS_COV_VALID;
        p->pos_sig_n_mm = cov_to_sigma_milli(g->pos_cov[0]);
        p->pos_sig_e_mm = cov_to_sigma_milli(g->pos_cov[3]);
        p->pos_sig_d_mm = cov_to_sigma_milli(g->pos_cov[5]);
        const float den = g->pos_cov[0] * g->pos_cov[3];
        float r = (den > 0.0f) ? (g->pos_cov[1] / sqrtf(den)) * 100.0f : 0.0f;
        r = (r > 100.0f) ? 100.0f : ((r < -100.0f) ? -100.0f : r);
        p->pos_corr_ne = (int8_t)lroundf(r);
    }
    else
    {
        p->pos_sig_n_mm = TELEM_GPSD_SIGMA_INVALID;
        p->pos_sig_e_mm = TELEM_GPSD_SIGMA_INVALID;
        p->pos_sig_d_mm = TELEM_GPSD_SIGMA_INVALID;
        p->pos_corr_ne = 0;
    }
    if ((g->cov_update_count != 0U) && (g->vel_cov_valid != 0U))
    {
        flags |= TELEM_GPSD_VEL_COV_VALID;
        p->vel_sig_n_mm_s = cov_to_sigma_milli(g->vel_cov[0]);
        p->vel_sig_e_mm_s = cov_to_sigma_milli(g->vel_cov[3]);
        p->vel_sig_d_mm_s = cov_to_sigma_milli(g->vel_cov[5]);
    }
    else
    {
        p->vel_sig_n_mm_s = TELEM_GPSD_SIGMA_INVALID;
        p->vel_sig_e_mm_s = TELEM_GPSD_SIGMA_INVALID;
        p->vel_sig_d_mm_s = TELEM_GPSD_SIGMA_INVALID;
    }
    if ((g->cov_update_count != 0U) && (g->cov_itow_ms == g->itow_ms))
        flags |= TELEM_GPSD_COV_SAME_EPOCH;
    flags |= (uint8_t)(((uint8_t)st->cov_cfg << TELEM_GPSD_COV_CFG_SHIFT) & TELEM_GPSD_COV_CFG_MASK);
    p->cov_flags = flags;

    p->ubx_ck_errors = (uint16_t)(st->ubx_ck_errors & 0xFFFFU);
    p->uart_errors = (uint16_t)(st->uart_errors & 0xFFFFU);
    p->rx_overflow = (uint16_t)(st->rx_overflow & 0xFFFFU);
    p->rx_age_ms = (st->rx_bytes == 0U) ? 255U : (uint8_t)clamp_u32(now - st->last_rx_tick, 255U);
    const uint8_t baud_code = (st->found_baud == GPS_DEFAULT_BAUD) ? 0U
                            : (st->found_baud == GPS_TARGET_BAUD)  ? 1U
                            : (st->found_baud == GPS_LEGACY_BAUD)  ? 2U : 3U;
    p->init_info = (uint8_t)(((uint8_t)st->init_result & TELEM_GPSD_INIT_RESULT_MASK) |
                             ((uint8_t)(baud_code << TELEM_GPSD_INIT_BAUD_SHIFT) & TELEM_GPSD_INIT_BAUD_MASK));
    p->nak_count = (uint8_t)(st->nak_count & 0xFFU);
}

static int16_t cov_to_rho(float cov_ij, float var_i, float var_j)
{
    const float den = var_i * var_j;
    if (!(den > 0.0f) || !(cov_ij == cov_ij))
        return 0;
    float r = cov_ij / sqrtf(den);
    r = (r > 1.0f) ? 1.0f : ((r < -1.0f) ? -1.0f : r);
    return (int16_t)lroundf(r * TELEM_GPSCOV_RHO_SCALE);
}

static void pack_cov3(const float c[6], uint16_t sig[3], int16_t rho[3])
{
    sig[0] = cov_to_sigma_milli(c[0]);
    sig[1] = cov_to_sigma_milli(c[3]);
    sig[2] = cov_to_sigma_milli(c[5]);
    rho[0] = cov_to_rho(c[1], c[0], c[3]);
    rho[1] = cov_to_rho(c[2], c[0], c[5]);
    rho[2] = cov_to_rho(c[4], c[3], c[5]);
}

static void build_gps_cov(Packet8_t *p, const ControlSystem_t *sys, uint16_t seq)
{
    p->id = TELEM_ID_GPS_COV;
    p->sequence = seq;
    p->pos_sig_n_mm = p->pos_sig_e_mm = p->pos_sig_d_mm = TELEM_GPSD_SIGMA_INVALID;
    p->vel_sig_n_mm_s = p->vel_sig_e_mm_s = p->vel_sig_d_mm_s = TELEM_GPSD_SIGMA_INVALID;
    if (sys == NULL)
        return;

    const GPS_Data_t *g = &sys->sensor.gps;
    if (g->cov_update_count == 0U)
        return;

    uint16_t sig[3];
    int16_t rho[3];
    uint8_t flags = 0U;
    p->cov_itow_ms = g->cov_itow_ms;

    if (g->pos_cov_valid != 0U)
    {
        flags |= TELEM_GPSD_POS_COV_VALID;
        pack_cov3(g->pos_cov, sig, rho);
        p->pos_sig_n_mm = sig[0];
        p->pos_sig_e_mm = sig[1];
        p->pos_sig_d_mm = sig[2];
        p->pos_rho_ne = rho[0];
        p->pos_rho_nd = rho[1];
        p->pos_rho_ed = rho[2];
    }
    if (g->vel_cov_valid != 0U)
    {
        flags |= TELEM_GPSD_VEL_COV_VALID;
        pack_cov3(g->vel_cov, sig, rho);
        p->vel_sig_n_mm_s = sig[0];
        p->vel_sig_e_mm_s = sig[1];
        p->vel_sig_d_mm_s = sig[2];
        p->vel_rho_ne = rho[0];
        p->vel_rho_nd = rho[1];
        p->vel_rho_ed = rho[2];
    }
    if (g->cov_itow_ms == g->itow_ms)
        flags |= TELEM_GPSD_COV_SAME_EPOCH;
    p->cov_flags = flags;
}

static void build_debug(Packet4_t *p, const ControlSystem_t *sys, uint16_t seq)
{
    p->id = TELEM_ID_DEBUG;
    p->sequence = seq;
    if (sys == NULL)
        return;

    p->mag_x = f32_to_i16(sys->state.mag.x, TELEM_MAG_SCALE);
    p->mag_y = f32_to_i16(sys->state.mag.y, TELEM_MAG_SCALE);
    p->mag_z = f32_to_i16(sys->state.mag.z, TELEM_MAG_SCALE);
    p->cf_bias_phi = f32_to_i16(sys->estimator.phi.bias, TELEM_CF_BIAS_SCALE);
    p->cf_bias_theta = f32_to_i16(sys->estimator.theta.bias, TELEM_CF_BIAS_SCALE);
    p->cf_weight_phi = f32_to_u8_weight(sys->estimator.phi.accel_weight);
    p->cf_weight_theta = f32_to_u8_weight(sys->estimator.theta.accel_weight);

    const AltitudeEstimator_t *e = &sys->alt_est;
    const AltSrc_t *as = &sys->alt_src;
    const uint8_t alt_source = (as->src == ALT_SRC_INS) ? TELEM_ALT_SOURCE_INS : (uint8_t)e->source;
    p->alt_h = f32_to_i16(as->h, TELEM_SCALE);
    p->alt_v = f32_to_i16(as->v, TELEM_SCALE);
    p->alt_z_sp = f32_to_i16(sys->signals.position_sp.z, TELEM_SCALE);
    p->alt_vz_sp = f32_to_i16(sys->signals.velocity_sp.vz, TELEM_SCALE);
    p->alt_tof_h = f32_to_i16(e->tof_height, TELEM_SCALE);
    p->alt_accel_bias = f32_to_i16(e->accel_bias, TELEM_SCALE);
    p->alt_flags = (uint8_t)(
        ((sys->alt_hold.engaged != 0U) ? TELEM_ALT_ENGAGED : 0U) |
        ((as->valid != 0U) ? TELEM_ALT_VALID : 0U) |
        ((alt_source << TELEM_ALT_SOURCE_SHIFT) & TELEM_ALT_SOURCE_MASK) |
        ((InsApp_AltWanted() != 0U) ? TELEM_ALT_INS_WANTED : 0U) |
        ((e->tof_rejected != 0U) ? TELEM_ALT_TOF_REJECTED : 0U) |
        (((sys->alt_hold.engaged != 0U) && (sys->alt_hold.blend < 1.0f))
            ? TELEM_ALT_BLENDING : 0U));
    p->throttle_stick = f32_to_u8_weight(sys->signals.throttle_stick);
    p->ctrl_flags = (uint8_t)(((g_rate_angle_pid_received != 0U) ? TELEM_CTRL_PID_RATE_ANGLE_SET : 0U) |
                              ((RcFailsafe_Active() != 0U) ? TELEM_CTRL_RC_FAILSAFE : 0U) |
                              (((RcFailsafe_Source() & RC_FS_SRC_NOFRAME) != 0U) ? TELEM_CTRL_RC_FS_NOFRAME : 0U) |
                              ((RcFailsafe_Descending() != 0U) ? TELEM_CTRL_RC_FS_DESCEND : 0U) |
                              (((Health_Warn() & HLT_ALT) != 0U) ? TELEM_CTRL_HLT_WARN_ALT : 0U) |
                              (((Health_Warn() & HLT_BATT) != 0U) ? TELEM_CTRL_HLT_WARN_BATT : 0U) |
                              (((Health_Warn() & (HLT_IMU | HLT_BARO)) != 0U) ? TELEM_CTRL_HLT_WARN_SENSOR : 0U) |
                              (((Health_Warn() & HLT_EST) != 0U) ? TELEM_CTRL_HLT_WARN_EST : 0U));
    p->alt_reanchor = e->reanchor_count;
    p->alt_stick_center = f32_to_u8_weight(sys->alt_hold.stick_center);
}

static void build_config(Packet5_t *p, const ControlSystem_t *sys, uint16_t seq)
{
    const float rad2deg = 180.0f / (float)M_PI;

    p->id = TELEM_ID_CONFIG;
    p->sequence = seq;
    if (sys != NULL)
    {
        p->euler_offset_x = f32_to_i16(sys->state.euler_offset.x * rad2deg, TELEM_SCALE);
        p->euler_offset_y = f32_to_i16(sys->state.euler_offset.y * rad2deg, TELEM_SCALE);
    }
    {
        const float kf_raw = Mixer_GetKF() * TELEM_KF_SCALE + 0.5f;
        p->kf = (uint16_t)((kf_raw > 65535.0f) ? 65535.0f : ((kf_raw < 0.0f) ? 0.0f : kf_raw));
    }
    PWM_GetMotorMap(p->motor_map);
    p->motor_test = PWM_MotorTest_Status();
    p->motor_test_duty = PWM_MotorTest_DutyX1000();

    {
        SchedulerDiag_t dg;
        Diag_Snapshot(&dg);
        p->imu_overflow = u32_to_u16_sat(imu_queue_stats.overflow);
        p->imu_dropped = u32_to_u16_sat(imu_queue_stats.dropped);
        p->imu_max_depth = (uint8_t)((imu_queue_stats.max_depth > 255U) ? 255U
                                                                         : imu_queue_stats.max_depth);
        imu_queue_stats.max_depth = 0U;
        p->loop_max_task = dg.loop_max_task;
        p->loop_max_us = dg.loop_max_us;
        p->tof_read_max_us = dg.tof_read_max_us;
        p->rf_max_rt = g_rf_max_rt_count;
        p->gyro_vib = f32_to_u16_sat(dg.gyro_vib_rms * (180.0f / (float)M_PI) * TELEM_VIB_GYRO_SCALE);
        p->accel_vib = f32_to_u16_sat(dg.accel_vib_rms * TELEM_VIB_ACCEL_SCALE);
    }
}

static int32_t m_to_cm_i32(float m)
{
    const float cm = m * 100.0f;
    if (cm > 2.0e9f)  return 2000000000L;
    if (cm < -2.0e9f) return -2000000000L;
    return (int32_t)cm;
}

static int16_t f32_to_i16_sat(float v)
{
    if (!(v == v))
        return 0;
    if (v > 32767.0f)  return 32767;
    if (v < -32767.0f) return -32767;
    return (int16_t)((v >= 0.0f) ? v + 0.5f : v - 0.5f);
}

static void build_status(Packet12_t *p, const ControlSystem_t *sys, uint16_t seq)
{
    const InsAppStatus_t *st = InsApp_Status();
    const RcSwitches_t *sw = Receiver_Switches();
    const uint32_t cyc_us = SystemCoreClock / 1000000U;
    p->id = TELEM_ID_STATUS;
    p->sequence = seq;
    p->ekf_state = st->state;
    p->ekf_flags = st->flags;
    p->ekf_nav = (uint8_t)((st->nav_gps ? 0x01U : 0U) | (st->nav_fallback ? 0x02U : 0U));
    p->ekf_run_id = st->run_id;
    p->ekf_n_nan = u32_to_u16_sat(st->n_nan);
    p->ekf_align_n = u32_to_u16_sat(st->align_n);
    p->ekf_align_ds = ((st->state == INS_ST_ALIGN) && (st->align_n != 0U)) ?
                      u32_to_u16_sat((TelemBlocks_Tick01() - st->t_align0) / 1000U) : 0U;
    p->ekf_n_fallback = u32_to_u16_sat(st->n_fallback);
    p->ekf_cpu_max_us = u32_to_u16_sat(st->cpu_max_cyc / cyc_us);
    p->ekf_cfg_crc = InsApp_CfgCrc();
    p->att_src = sys->att_src.src;
    p->att_n_switch = u32_to_u16_sat(sys->att_src.n_switch);
    p->rc_sw = (uint8_t)((sw->swa & 1U) | ((sw->swb & 1U) << 1) | ((sw->swc & 3U) << 2) | ((sw->swd & 1U) << 4));
    p->arm_mask = ArmCheck_Mask();
    p->health = Health_Get();
    p->gps_ok = sys->gps_nav.gps_ok;
    p->tv_def_crc = TelemVars_DefCrc();
}

static void build_poshold(Packet11_t *p, const ControlSystem_t *sys, uint16_t seq)
{
    p->id = TELEM_ID_POSHOLD;
    p->sequence = seq;
    if (sys == NULL)
        return;
    const PosHold_t *h = &sys->pos_hold;
    p->flags = PosHold_Flags(h);
    p->why = h->why;
    p->err_n_cm = f32_to_i16_sat((h->sp[0] - h->p[0]) * 100.0f);
    p->err_e_cm = f32_to_i16_sat((h->sp[1] - h->p[1]) * 100.0f);
    p->pos_n_cm = m_to_cm_i32(h->p[0]);
    p->pos_e_cm = m_to_cm_i32(h->p[1]);
    p->vel_n_mm_s = f32_to_i16_sat(h->v[0] * 1000.0f);
    p->vel_e_mm_s = f32_to_i16_sat(h->v[1] * 1000.0f);
    p->vsp_n_mm_s = f32_to_i16_sat(h->v_sp[0] * 1000.0f);
    p->vsp_e_mm_s = f32_to_i16_sat(h->v_sp[1] * 1000.0f);
    p->roll_sp_mrad = f32_to_i16_sat(h->roll * 1000.0f);
    p->pitch_sp_mrad = f32_to_i16_sat(h->pitch * 1000.0f);
    p->n_engage = h->n_engage;
    p->n_release = h->n_release;
    p->n_jump = h->n_jump;
}

static void build_nav(Packet6_t *p, const ControlSystem_t *sys, uint16_t seq)
{
    p->id = TELEM_ID_NAV;
    p->sequence = seq;
    if (sys == NULL)
        return;

    const GpsNav_t *n = &sys->gps_nav;
    p->flags = (uint8_t)((n->gps_ok ? TELEM_NAV_GPS_OK : 0U) |
                         (n->home_set ? TELEM_NAV_HOME_SET : 0U));
    p->fail_reasons = n->fail_reasons;
    p->pos_n_cm = m_to_cm_i32(n->pos_n);
    p->pos_e_cm = m_to_cm_i32(n->pos_e);
    p->pos_d_cm = m_to_cm_i32(n->pos_d);

    const GPS_RxConfig_t *rc = GPS_GetConfig();
    const GpsNavConfig_t *nc = GpsNav_GetConfig();
    const GPS_CfgStatus_t st = GPS_GetConfigStatus();
    p->gps_meas_period_ms = rc->meas_period_ms;
    p->gps_gnss_mask = rc->gnss_mask;
    p->gps_dynmodel = rc->dynmodel;
    p->gps_min_elev_deg = rc->min_elev_deg;
    p->gps_min_cno_dbhz = rc->min_cno_dbhz;
    p->nav_min_sv = nc->min_sv;
    p->nav_hacc_on_cm = f32_to_u16_sat(nc->hacc_on_m * 100.0f);
    p->nav_hacc_off_cm = f32_to_u16_sat(nc->hacc_off_m * 100.0f);
    p->nav_sacc_max_cm_s = (uint8_t)((nc->sacc_max_m_s * 100.0f > 255.0f) ? 255U
                                     : (uint8_t)(nc->sacc_max_m_s * 100.0f));
    p->gps_cfg_status = (uint8_t)(((uint8_t)st & TELEM_GPS_CFG_STATUS_MASK) |
                                  ((nc->from_pc != 0U) ? TELEM_GPS_CFG_NAV_FROM_PC : 0U) |
                                  ((st != GPS_CFG_IDLE) ? TELEM_GPS_CFG_RX_FROM_PC : 0U));
    p->gps_cfg_count = GPS_GetConfigCount();
}

static void build_fault(Packet10_t *p, uint16_t seq)
{
    static uint8_t cursor = 0U;

    p->id = TELEM_ID_FAULT;
    p->sequence = seq;
    const uint32_t latched = Fault_Latched();
    p->latched = latched;

    p->arm_block = ArmCheck_Mask();

    uint8_t filled = 0U;
    const uint8_t start = cursor;
    for (uint8_t step = 0U; (step < (uint8_t)FAULT_N) && (filled < TELEM_FAULT_ENTRIES); step++)
    {
        const uint8_t k = (uint8_t)((start + step) % (uint8_t)FAULT_N);
        if (((latched >> k) & 1UL) == 0U)
            continue;
        FaultEntry_t f;
        if (Fault_Snapshot((FaultSrc_t)k, &f) == 0U)
            continue;
        TelemFaultEntry_t *t = &p->e[filled++];
        t->src = k;
        t->code = f.last_code;
        t->count = f.count;
        t->detail = f.last_detail;
        t->last_ms = f.last_ms;
        cursor = (uint8_t)((k + 1U) % (uint8_t)FAULT_N);
    }
    for (; filled < TELEM_FAULT_ENTRIES; filled++)
        p->e[filled].src = TELEM_FAULT_SRC_NONE;
}

static void buildTelemetryFrame(TelemetryFrame96_t *frame, uint16_t seq)
{
    const ControlSystem_t *sys = g_rf24_sys;

    memset(frame, 0, sizeof(*frame));
    build_state(&frame->p1, sys, seq);
    build_control(&frame->p2, sys, seq);

    switch (seq & 0x07U)
    {
    case 0U:
    case 4U:  build_gps(&frame->slot.gps, sys, seq);             break;
    case 3U:  build_gps_debug(&frame->slot.gps_debug, sys, seq); break;
    case 7U:
        if ((seq & 0x08U) != 0U)
            build_status(&frame->slot.status, sys, seq);
        else
            build_gps_cov(&frame->slot.gps_cov, sys, seq);
        break;
    case 2U:  build_debug(&frame->slot.debug, sys, seq);         break;
    case 6U:
        if ((seq & 0x08U) != 0U)
            build_fault(&frame->slot.fault, seq);
        else
            build_config(&frame->slot.config, sys, seq);
        break;
    case 5U:
        if ((seq & 0x08U) != 0U)
            build_poshold(&frame->slot.poshold, sys, seq);
        else
            build_nav(&frame->slot.nav, sys, seq);
        break;
    default:  build_nav(&frame->slot.nav, sys, seq);             break;
    }
}

/* ============================================================
 *                     DEBUG MODE FRAME
 * ============================================================ */
static uint16_t f32_to_u16_scaled(float v, float scale)
{
    return f32_to_u16_sat(v * scale);
}

static void buildDebugFrame(DebugFrame96_t *frame, uint16_t seq)
{
    const ControlSystem_t *sys = g_rf24_sys;
    const uint32_t now_ms = HAL_GetTick();
    PacketDbgA_t *a = &frame->a;
    PacketDbgB_t *b = &frame->b;
    PacketDbgC_t *c = &frame->c;

    memset(frame, 0, sizeof(*frame));
    a->id = TELEM_ID_DBG_A;
    b->id = TELEM_ID_DBG_B;
    c->id = TELEM_ID_DBG_C;
    a->sequence = seq;
    b->sequence = seq;
    c->sequence = seq;

    a->drone_tick_ms = (uint16_t)(now_ms & 0xFFFFU);
    a->mode = (uint8_t)FlightMode_Get();
    a->dbg_flags = DebugMode_Flags();
    a->ack_code = g_last_pid_code;
    a->ack_seq16 = g_last_pid_seq16;
    for (uint8_t i = 0U; i < 4U; i++)
    {
        a->duty[i] = f32_to_u16_scaled(DebugMode_Applied(i), TELEM_DBG_DUTY_SCALE);
        c->duty_target[i] = (uint8_t)f32_to_u16_scaled(DebugMode_Target(i), TELEM_DBG_TARGET_SCALE);
    }
    a->hb_age_ms = DebugMode_HeartbeatAgeMs(now_ms);
    a->imu_gap_count = (uint8_t)(Scheduler_GetImuGapCount() & 0xFFU);
    a->cmd_count = DebugMode_CommandCount();
    b->mag_seq = DebugMode_MagSeq();
    b->tof_sample_sequence = tof_sample_sequence;
    b->rf_max_rt = g_rf_max_rt_count;
    c->status_flags = build_status_flags(sys);
    if (sys == NULL)
        return;

    {
        const float mv = sys->sensor.battery * 1000.0f + 0.5f;
        a->battery_mv = (uint16_t)((mv > 65535.0f) ? 65535.0f : ((mv < 0.0f) ? 0.0f : mv));
    }
    a->baro_pa = sys->sensor.baro.pressure;
    a->baro_temp = f32_to_i16(sys->sensor.baro.temperature, TELEM_TEMP_SCALE);
    a->baro_seq = sys->sensor.baro.seq;

    b->mag_raw[0] = f32_to_i16(sys->sensor.imu.mx, TELEM_MAG_SCALE);
    b->mag_raw[1] = f32_to_i16(sys->sensor.imu.my, TELEM_MAG_SCALE);
    b->mag_raw[2] = f32_to_i16(sys->sensor.imu.mz, TELEM_MAG_SCALE);
    b->accel_raw[0] = f32_to_i16(sys->sensor.imu.ax, TELEM_DBG_ACC_SCALE);
    b->accel_raw[1] = f32_to_i16(sys->sensor.imu.ay, TELEM_DBG_ACC_SCALE);
    b->accel_raw[2] = f32_to_i16(sys->sensor.imu.az, TELEM_DBG_ACC_SCALE);
    b->gyro_raw[0] = f32_to_i16(sys->sensor.imu.gx, TELEM_DBG_GYRO_SCALE);
    b->gyro_raw[1] = f32_to_i16(sys->sensor.imu.gy, TELEM_DBG_GYRO_SCALE);
    b->gyro_raw[2] = f32_to_i16(sys->sensor.imu.gz, TELEM_DBG_GYRO_SCALE);
    b->imu_temp = f32_to_i16(sys->sensor.imu.temp_c, TELEM_TEMP_SCALE);
    b->distance = (int16_t)sys->sensor.distance;

    c->euler[0] = f32_to_i16(sys->state.euler.x, TELEM_SCALE);
    c->euler[1] = f32_to_i16(sys->state.euler.y, TELEM_SCALE);
    c->euler[2] = f32_to_i16(sys->state.euler.z, TELEM_SCALE);
    c->mag_filt[0] = f32_to_i16(sys->state.mag.x, TELEM_MAG_SCALE);
    c->mag_filt[1] = f32_to_i16(sys->state.mag.y, TELEM_MAG_SCALE);
    c->mag_filt[2] = f32_to_i16(sys->state.mag.z, TELEM_MAG_SCALE);
    c->baro_filt = sys->state.baro_altitude;
    c->accel_body[0] = f32_to_i16(sys->state.accel_body.x, TELEM_SCALE);
    c->accel_body[1] = f32_to_i16(sys->state.accel_body.y, TELEM_SCALE);
    c->accel_body[2] = f32_to_i16(sys->state.accel_body.z, TELEM_SCALE);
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

static uint8_t buildLegacyPacket(uint8_t packet_id, uint8_t out[32], uint16_t seq)
{
    const ControlSystem_t *sys = g_rf24_sys;
    switch (packet_id)
    {
    case TELEM_ID_CONTROL:   build_control((Packet2_t *)out, sys, seq);   return 1U;
    case TELEM_ID_GPS:       build_gps((Packet3_t *)out, sys, seq);       return 1U;
    case TELEM_ID_DEBUG:     build_debug((Packet4_t *)out, sys, seq);     return 1U;
    case TELEM_ID_CONFIG:    build_config((Packet5_t *)out, sys, seq);    return 1U;
    case TELEM_ID_NAV:       build_nav((Packet6_t *)out, sys, seq);       return 1U;
    case TELEM_ID_GPS_DEBUG: build_gps_debug((Packet7_t *)out, sys, seq); return 1U;
    case TELEM_ID_GPS_COV:   build_gps_cov((Packet8_t *)out, sys, seq);   return 1U;
    case TELEM_ID_FAULT:     build_fault((Packet10_t *)out, seq);         return 1U;
    case TELEM_ID_POSHOLD:   build_poshold((Packet11_t *)out, sys, seq);  return 1U;
    case TELEM_ID_STATUS:    build_status((Packet12_t *)out, sys, seq);   return 1U;
    case TELEM_ID_DBG_A:
    case TELEM_ID_DBG_B:
    case TELEM_ID_DBG_C:
    {
        DebugFrame96_t dbg;
        buildDebugFrame(&dbg, seq);
        const uint8_t *src = (packet_id == TELEM_ID_DBG_A) ? (const uint8_t *)&dbg.a :
                             (packet_id == TELEM_ID_DBG_B) ? (const uint8_t *)&dbg.b :
                                                             (const uint8_t *)&dbg.c;
        memcpy(out, src, 32U);
        return 1U;
    }
    default:
        return 0U;
    }
}

static void buildBlockFrame(BlockFrame96_t *frame, uint16_t seq)
{
    memset(&frame->p1, 0, sizeof(frame->p1));
    build_state(&frame->p1, g_rf24_sys, seq);
    TelemBlocks_Pack(frame->c, seq, g_rf24_sys, buildLegacyPacket);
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
        buildDebugFrame(&frame.debug, sequence++);
    else
        buildTelemetryFrame(&frame.normal, sequence++);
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
    }
}