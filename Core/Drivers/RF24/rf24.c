#include "main.h"
#include "rf24.h"
#include "TOF/tof.h"
#include "controller_scheduler.h"
#include "controller_scheduler_tasks.h"
#include "IMU/accel_offset.h"
#include <string.h>
extern SPI_HandleTypeDef hspi1;

static ControlSystem_t *g_rf24_sys = NULL;
static PidRxAssembler_t g_pid_rx = {0};
static uint8_t g_last_pid_code = 0;
static uint16_t g_last_pid_seq16 = 0;

uint8_t sending = 0;
uint16_t sequence = 0;

#define RF24_TX_STUCK_TIMEOUT_MS   500U
/* ESP32 cat lenh 42 byte thanh 2 ACK payload: 32 + 10 byte (PID_CHUNK0/1_SIZE) */
#define RF24_CMD_CHUNK0_LEN        32U
#define RF24_CMD_CHUNK1_LEN        10U
_Static_assert(RF24_CMD_CHUNK0_LEN + RF24_CMD_CHUNK1_LEN == sizeof(RxPidRateAngle_t),
               "Command chunks must add up to the 42-byte command");
_Static_assert(sizeof(AckPayload_t) != RF24_CMD_CHUNK0_LEN &&
               sizeof(AckPayload_t) != RF24_CMD_CHUNK1_LEN,
               "Status ACK length must differ from command chunk lengths");

uint8_t readReg(uint8_t reg);

static uint32_t g_rf24_tx_started_at_ms = 0U;

/* =========================================================
   SPI TRANSFER
   ========================================================= */

static uint8_t spi(uint8_t data)
{
    uint8_t rx = 0xFFU;

    (void)HAL_SPI_TransmitReceive(&hspi1, &data, &rx, 1, 10U);

    return rx;
}

/* =========================================================
   REGISTER WRITE
   ========================================================= */
uint8_t readReg(uint8_t reg)
{
    uint8_t tx[2];
    uint8_t rx[2] = {0xFFU, 0xFFU};

    tx[0] = 0x00 | (reg & 0x1F);
    tx[1] = 0xFF;

    RF24_CSN_LOW();

    (void)HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2, 10U);

    RF24_CSN_HIGH();

    return rx[1];
}
static void writeReg(uint8_t reg,uint8_t val)
{
    RF24_CSN_LOW();

    spi(CMD_W_REGISTER | reg);
    spi(val);

    RF24_CSN_HIGH();
}

static void writeBuf(uint8_t reg,uint8_t *buf,uint8_t len)
{
    RF24_CSN_LOW();

    spi(CMD_W_REGISTER | reg);

    (void)HAL_SPI_Transmit(&hspi1, buf, len, 10U);

    RF24_CSN_HIGH();
}

/* =========================================================
   PAYLOAD
   ========================================================= */
static void readPayload(uint8_t *buf,uint8_t len)
{
    RF24_CSN_LOW();

    spi(CMD_R_RX_PAYLOAD);

    (void)HAL_SPI_Receive(&hspi1, buf, len, 10U);

    RF24_CSN_HIGH();
}
static void writePayload(uint8_t *buf,uint8_t len)
{
    RF24_CSN_LOW();

    spi(CMD_W_TX_PAYLOAD);

    (void)HAL_SPI_Transmit(&hspi1, buf, len, 10U);

    RF24_CSN_HIGH();
}

static void flushTX()
{
    RF24_CSN_LOW();

    spi(CMD_FLUSH_TX);

    RF24_CSN_HIGH();
}
static void flushRX()
{
    RF24_CSN_LOW();

    spi(CMD_FLUSH_RX);

    RF24_CSN_HIGH();
}
static void writeCmd(uint8_t cmd,uint8_t val)
{
    RF24_CSN_LOW();

    spi(cmd);
    spi(val);

    RF24_CSN_HIGH();
}

uint8_t readPayloadWidth()
{
    uint8_t w;

    RF24_CSN_LOW();
    spi(CMD_R_RX_PL_WID);
    w = spi(0xFF);
    RF24_CSN_HIGH();

    return w;
}
/* =========================================================
   INIT
   ========================================================= */

void NRF24_Init(void)
{
    RF24_CE_LOW();
    flushTX();
    flushRX();
    writeReg(REG_STATUS,0x70);
    writeReg(REG_CONFIG,0x00); // power down
    HAL_Delay(5);


    writeCmd(0x50,0x73);

    writeReg(0x1D,0x06);
    writeReg(0x1C,0x01);
    uint8_t addr[5]={'D','R','O','N','E'};

    writeBuf(REG_TX_ADDR,addr,5);
    writeBuf(REG_RX_ADDR_P0,addr,5);
    
    /* bật auto ack */

    writeReg(REG_EN_AA,0x01);

    writeReg(REG_EN_RXADDR,0x01);

    writeReg(REG_SETUP_AW,0x03);

    writeReg(REG_RF_CH,0);

    writeReg(REG_RF_SETUP,0x0E);  

    writeReg(REG_RX_PW_P0,32);

    /* auto retry */

    writeReg(REG_SETUP_RETR,0xff);           // SETUP_RETR

    writeReg(REG_STATUS,0x70);

    writeReg(REG_CONFIG,0x0E);     // PWR_UP + CRC + TX

    HAL_Delay(5);

    flushTX();

}
static void pidAssemblerReset(void);

/* Dua link ve trang thai sach sau RESET ALL (lenh reset den tu chinh ACK
 * payload cua burst dang gui). Reset sensor chay blocking ~1-2 s voi TIM6 tat:
 *  - burst TX dang do (sending = 1, CE = 1) va RX FIFO con ACK payload cu,
 *  - co IRQ trong g_flag bi xoa -> chan IRQ nRF ket o muc LOW, EXTI suon
 *    xuong khong bao gio kich lai.
 * Xoa het: CE low, flush TX/RX, clear STATUS (nha chan IRQ), bo ghep lenh. */
void NRF24_ResetLink(void)
{
    RF24_CE_LOW();
    flushTX();
    flushRX();
    writeReg(REG_STATUS, STATUS_RX_DR | STATUS_TX_DS | STATUS_MAX_RT);
    writeReg(REG_CONFIG, 0x0E);   /* PWR_UP + CRC + PTX, phong khi bi mat */
    sending = 0U;
    g_rf24_tx_started_at_ms = HAL_GetTick();
    pidAssemblerReset();
}

void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000);

    while ((DWT->CYCCNT - start) < ticks);
}
/* =========================================================
   SEND
   ========================================================= */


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

        /* Offset accel di chung ID/kich thuoc goi reset (ESP32 chi chuyen
         * goi 42 byte co ID 0x1001/0x1002/0x3001), phan biet bang magic.
         * values[1..3] = offset X/Y/Z [m/s^2] * ACCEL_OFFSET_RX_SCALE */
        if (pkt.values[0] == (int16_t)RX_ACCEL_OFFSET_MAGIC)
        {
            float offset[3];
            for (uint8_t axis = 0U; axis < 3U; axis++)
            {
                offset[axis] = (float)pkt.values[1U + axis] / ACCEL_OFFSET_RX_SCALE;
            }
            const float deg2rad = (float)M_PI / 180.0f;
            Controller_ApplyAccelCalibration(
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
            (void)Scheduler_SetFlightTuning(&tuning);
            g_last_pid_code = 7U;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return true;
        }

        if (pkt.values[0] == (int16_t)RX_FILTER_TUNING_MAGIC)
        {
            FilterTuning_t tuning;
            tuning.gyro_cutoff_hz  = (float)pkt.values[1] / FILTER_CUTOFF_RX_SCALE;
            tuning.accel_cutoff_hz = (float)pkt.values[2] / FILTER_CUTOFF_RX_SCALE;
            tuning.cf_alpha_ground = 1.0f - (float)(uint16_t)pkt.values[3] / FILTER_ALPHA_RX_SCALE;
            tuning.cf_alpha_flight = 1.0f - (float)(uint16_t)pkt.values[4] / FILTER_ALPHA_RX_SCALE;
            /* PC cu khong gui values[5] (= 0) -> mac dinh chi gyro khi bay */
            tuning.accel_in_flight =
                ((((uint16_t)pkt.values[5]) & FILTER_FLAG_ACCEL_IN_FLIGHT) != 0U) ? 1U : 0U;
            (void)Controller_SetFilterTuning(sys, &tuning);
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
            if (!Controller_SetKF(kf))
            {
                return false;   /* ngoai gioi han -> khong ack, PC se bao timeout */
            }
            g_last_pid_code = KF_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return true;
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
        /* ACK cho PC (truoc day reset khong co ACK -> PC khong biet drone da
         * nhan). PC gui lai cung seq toi khi thay ACK: seq da thuc hien roi
         * thi chi ACK lai, KHONG reset lan nua. g_last_* nam ngoai sys nen
         * con nguyen sau reset -> telemetry sau reset van mang ACK nay. */
        {
            /* Chi chong trung trong RESET_DEDUP_MS (PC gui lai trong ~2.4 s):
             * mo lai app PC thi seq bat dau lai tu 0 -> lenh moi van phai reset. */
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

static void buildTestFrame(TelemetryFrame96_t *frame, uint16_t seq)
{
    memset(frame, 0, sizeof(*frame));
    const ControlSystem_t *sys = g_rf24_sys;
    const float rad2deg = 180.0f / (float)M_PI;

    frame->p1.id = 1;
    frame->p1.sequence = seq;
    frame->p1.u_esc_fl = f32_to_i16(sys ? sys->signals.u_esc.fl : 0.0f, TELEM_SCALE);
    frame->p1.u_esc_fr = f32_to_i16(sys ? sys->signals.u_esc.fr : 0.0f, TELEM_SCALE);
    frame->p1.u_esc_bl = f32_to_i16(sys ? sys->signals.u_esc.bl : 0.0f, TELEM_SCALE);
    frame->p1.u_esc_br = f32_to_i16(sys ? sys->signals.u_esc.br : 0.0f, TELEM_SCALE);
    frame->p1.omega_body_x = sys ? sys->state.omega_body.x : 0.0f;
    frame->p1.omega_body_y = sys ? sys->state.omega_body.y : 0.0f;
    frame->p1.omega_body_z = sys ? sys->state.omega_body.z : 0.0f;
    frame->p1.status_flags = (uint16_t)((AccelOffset_IsValid() ? TELEM_STATUS_ACCEL_OFFSET_VALID : 0U) |
                                        (Scheduler_IsOnGround() ? TELEM_STATUS_ON_GROUND : 0U) |
                                        (Scheduler_FlightTuningReceived() ? TELEM_STATUS_FLIGHT_TUNING_SET : 0U) |
                                        (Controller_FilterTuningReceived() ? TELEM_STATUS_FILTER_TUNING_SET : 0U) |
                                        (Controller_KFReceived() ? TELEM_STATUS_KF_SET : 0U) |
                                        (Controller_GetFilterTuning()->accel_in_flight
                                             ? TELEM_STATUS_ACCEL_IN_FLIGHT : 0U) |
                                        ((sys && (sys->reset_calib.angle_active || sys->reset_calib.rate_active))
                                             ? TELEM_STATUS_CALIBRATING : 0U) |
                                        Scheduler_ResetStatusBits());
    frame->p1.battery = sys ? sys->sensor.battery : 0.0f;
    frame->p1.cf_weight_phi = f32_to_u8_weight(sys ? sys->estimator.phi.accel_weight : 0.0f);
    frame->p1.cf_weight_theta = f32_to_u8_weight(sys ? sys->estimator.theta.accel_weight : 0.0f);
    frame->p1.reserved = (uint8_t)(0xA0u | (g_last_pid_code & 0x0Fu));

    frame->p2.id = 2;
    frame->p2.sequence = seq;
    frame->p2.angle_sp_roll = f32_to_i16(sys ? sys->signals.angle_sp.roll : 0.0f, TELEM_SCALE);
    frame->p2.angle_sp_pitch = f32_to_i16(sys ? sys->signals.angle_sp.pitch : 0.0f, TELEM_SCALE);
    frame->p2.distance = (int16_t)(sys ? sys->sensor.distance : 0);
    frame->p2.euler_x = f32_to_i16(sys ? sys->state.euler.x : 0.0f, TELEM_SCALE);
    frame->p2.euler_y = f32_to_i16(sys ? sys->state.euler.y : 0.0f, TELEM_SCALE);
    frame->p2.euler_z = f32_to_i16(sys ? sys->state.euler.z : 0.0f, TELEM_SCALE);
    frame->p2.accel_body_x = f32_to_i16(sys ? sys->state.accel_body.x : 0.0f, TELEM_SCALE);
    frame->p2.accel_body_y = f32_to_i16(sys ? sys->state.accel_body.y : 0.0f, TELEM_SCALE);
    frame->p2.accel_body_z = f32_to_i16(sys ? sys->state.accel_body.z : 0.0f, TELEM_SCALE);
    frame->p2.tof_sample_sequence = tof_sample_sequence;
    frame->p2.thrust_sp = sys ? sys->signals.thrust_sp : 0.0f;
    frame->p2.baro_pressure = sys ? sys->state.baro_altitude : 0.0f;
    frame->p2.reserved = (uint8_t)(g_last_pid_seq16 & 0xFFu);

    frame->p3.id = 3;
    frame->p3.sequence = seq;
    frame->p3.sp_p = f32_to_i16(sys ? sys->signals.rate_sp.p : 0.0f, TELEM_SCALE);
    frame->p3.sp_q = f32_to_i16(sys ? sys->signals.rate_sp.q : 0.0f, TELEM_SCALE);
    frame->p3.sp_r = f32_to_i16(sys ? sys->signals.rate_sp.r : 0.0f, TELEM_SCALE);
    frame->p3.tau_x = f32_to_i16(sys ? sys->signals.torque_pid.tau_x : 0.0f, TELEM_SCALE);
    frame->p3.tau_y = f32_to_i16(sys ? sys->signals.torque_pid.tau_y : 0.0f, TELEM_SCALE);
    frame->p3.tau_z = f32_to_i16(sys ? sys->signals.torque_pid.tau_z : 0.0f, TELEM_SCALE);
    /* euler_offset (= -trim) gui theo deg * TELEM_SCALE (0.001 deg) */
    frame->p3.euler_offset_x = f32_to_i16(sys ? sys->state.euler_offset.x * rad2deg : 0.0f, TELEM_SCALE);
    frame->p3.euler_offset_y = f32_to_i16(sys ? sys->state.euler_offset.y * rad2deg : 0.0f, TELEM_SCALE);
    frame->p3.mag_x = f32_to_i16(sys ? sys->state.mag.x : 0.0f, TELEM_MAG_SCALE);
    frame->p3.mag_y = f32_to_i16(sys ? sys->state.mag.y : 0.0f, TELEM_MAG_SCALE);
    frame->p3.mag_z = f32_to_i16(sys ? sys->state.mag.z : 0.0f, TELEM_MAG_SCALE);
    frame->p3.cf_bias_phi = f32_to_i16(sys ? sys->estimator.phi.bias : 0.0f, TELEM_CF_BIAS_SCALE);
    frame->p3.cf_bias_theta = f32_to_i16(sys ? sys->estimator.theta.bias : 0.0f, TELEM_CF_BIAS_SCALE);
    {
        const float kf_raw = Controller_GetKF() * TELEM_KF_SCALE + 0.5f;
        frame->p3.kf = (uint16_t)((kf_raw > 65535.0f) ? 65535.0f : ((kf_raw < 0.0f) ? 0.0f : kf_raw));
    }
    frame->p3.reserved = (uint8_t)((g_last_pid_seq16 >> 8) & 0xFFu);
}

void NRF24_Send(void)
{
    if (sending || ((readReg(REG_FIFO_STATUS) & FIFO_RX_EMPTY) == 0U))
    {
        /* Drain pending RX data even if the radio IRQ was missed or delayed. */
        NRF24_IRQHandler();
    }

    if (sending)
    {
        if ((HAL_GetTick() - g_rf24_tx_started_at_ms) >= RF24_TX_STUCK_TIMEOUT_MS)
        {
            RF24_CE_LOW();
            flushTX();
            writeReg(REG_STATUS, STATUS_RX_DR | STATUS_TX_DS | STATUS_MAX_RT);
            sending = 0U;
        }
        else
        {
            return;
        }
    }

    TelemetryFrame96_t frame;
    buildTestFrame(&frame, sequence++);
    uint8_t *msg = (uint8_t *)&frame;

    RF24_CE_LOW();
    flushTX();
    writeReg(REG_STATUS, STATUS_RX_DR | STATUS_TX_DS | STATUS_MAX_RT);

    for (int p = 0; p < 3; p++)
    {
        writePayload(&msg[p * 32], 32);
    }

    g_rf24_tx_started_at_ms = HAL_GetTick();
    sending = 1;
    RF24_CE_HIGH();
}

void NRF24_IRQHandler(void)
{
    uint8_t status = readReg(REG_STATUS);

    if (status & STATUS_MAX_RT)
    {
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

            /* Phan loai theo DO DAI (do chip bao qua R_RX_PL_WID), khong theo
             * 2 byte dau: ACK trang thai 5 byte co byte 0..1 = id goi + byte
             * thap sequence, co the trung ID lenh (vd 01 10 = 0x1001).
             *  - 5 byte : ACK trang thai -> bo qua, khong dong vao bo ghep
             *  - 32 byte: manh dau lenh  -> bat dau ghep moi (ID phai hop le)
             *  - 10 byte: manh cuoi      -> chi nhan khi da co dung manh dau
             *  - khac   : khong hop le   -> huy lenh dang ghep */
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