#include "gps.h"
#include "usart.h"
#include "6_Runtime/scheduler.h"
#include "5_Supervisor/fault_report.h"
#include <string.h>

static UART_HandleTypeDef *gps_huart = NULL;

static uint8_t gps_rx_buf[GPS_RX_BUFFER_SIZE];

static volatile uint16_t rx_dma_pos = 0U;
static uint16_t rx_read_pos = 0U;
static volatile uint32_t rx_total_written = 0U;
static uint32_t rx_total_read = 0U;

static GPS_Stats_t stats;

typedef enum {
    UBX_ST_SYNC1 = 0,
    UBX_ST_SYNC2,
    UBX_ST_CLASS,
    UBX_ST_ID,
    UBX_ST_LEN1,
    UBX_ST_LEN2,
    UBX_ST_PAYLOAD,
    UBX_ST_CK_A,
    UBX_ST_CK_B,
} UbxState_t;

static UbxState_t ubx_state = UBX_ST_SYNC1;
static GPS_UbxFrame_t ubx_rx;
static uint16_t ubx_idx = 0U;
static uint8_t ubx_ck_a = 0U;
static uint8_t ubx_ck_b = 0U;
static uint8_t ubx_rx_ck_a = 0U;

static void ubx_handle_frame(const GPS_UbxFrame_t *f);

/* ============================================================
 *                             RX
 * ============================================================ */

static DrvStatus_t gps_start_rx(void)
{
    HAL_StatusTypeDef st;

    rx_dma_pos = 0U;
    rx_read_pos = 0U;
    rx_total_written = 0U;
    rx_total_read = 0U;

    st = HAL_UARTEx_ReceiveToIdle_DMA(gps_huart, gps_rx_buf, GPS_RX_BUFFER_SIZE);
    if (st != HAL_OK)
        (void)Fault_Hal(FAULT_UART_GPS, st, HAL_UART_GetError(gps_huart));
    return Fault_FromHal(st);
}

static DrvStatus_t gps_configure(void);

DrvStatus_t GPS_Init(UART_HandleTypeDef *huart)
{
    if (huart == NULL)
        return DRV_ERR_PARAM;

    gps_huart = huart;
    memset(&stats, 0, sizeof(stats));
    ubx_state = UBX_ST_SYNC1;

    const DrvStatus_t st = gps_configure();
    if (st != DRV_OK)
        Fault_Report(FAULT_GPS_LINK, st, FAULT_DET_GPS_INIT | (uint32_t)stats.init_result);
    return st;
}

DrvStatus_t GPS_SetBaud(uint32_t baud)
{
    if (gps_huart == NULL)
        return DRV_ERR_NOT_INIT;

    (void)HAL_UART_Abort(gps_huart);

    gps_huart->Init.BaudRate = baud;
    const HAL_StatusTypeDef init_st = HAL_UART_Init(gps_huart);
    if (init_st != HAL_OK)
        return Fault_Hal(FAULT_UART_GPS, init_st, baud);

    stats.baud = baud;
    ubx_state = UBX_ST_SYNC1;

    return gps_start_rx();
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if ((gps_huart == NULL) || (huart != gps_huart))
        return;

    uint16_t pos = (Size >= GPS_RX_BUFFER_SIZE) ? 0U : Size;
    uint16_t old = rx_dma_pos;
    uint16_t n = (pos >= old) ? (uint16_t)(pos - old)
                              : (uint16_t)(GPS_RX_BUFFER_SIZE - old + pos);

    rx_dma_pos = pos;
    rx_total_written += n;
    stats.rx_bytes += n;
    stats.rx_events++;
    if (n != 0U)
    {
        stats.last_rx_tick = HAL_GetTick();
        Scheduler_SetFlagFromISR(FLAG_GPS);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if ((gps_huart == NULL) || (huart != gps_huart))
        return;

    stats.uart_errors++;
    Fault_Report(FAULT_UART_GPS, DRV_ERR_BUS, huart->ErrorCode);
    (void)HAL_UART_AbortReceive(gps_huart);
    (void)gps_start_rx();
}

uint16_t GPS_Available(void)
{
    uint32_t pending;

    __disable_irq();
    pending = rx_total_written - rx_total_read;
    __enable_irq();

    if (pending > GPS_RX_BUFFER_SIZE)
        pending = GPS_RX_BUFFER_SIZE;
    return (uint16_t)pending;
}

uint16_t GPS_Read(uint8_t *dst, uint16_t max)
{
    uint32_t written;
    uint16_t dma_pos;

    if ((dst == NULL) || (max == 0U))
        return 0U;

    __disable_irq();
    written = rx_total_written;
    dma_pos = rx_dma_pos;
    __enable_irq();

    uint32_t pending = written - rx_total_read;

    if (pending > GPS_RX_BUFFER_SIZE)
    {
        stats.rx_overflow += pending - GPS_RX_BUFFER_SIZE;
        Fault_Report(FAULT_GPS_PROTO, DRV_ERR_BUSY, FAULT_DET_GPS_RX_OVERFLOW);
        rx_total_read = written - GPS_RX_BUFFER_SIZE;
        rx_read_pos = dma_pos;
        pending = GPS_RX_BUFFER_SIZE;
    }

    uint16_t count = (pending < max) ? (uint16_t)pending : max;
    for (uint16_t i = 0U; i < count; i++)
    {
        dst[i] = gps_rx_buf[rx_read_pos];
        rx_read_pos++;
        if (rx_read_pos >= GPS_RX_BUFFER_SIZE)
            rx_read_pos = 0U;
    }
    rx_total_read += count;
    return count;
}

/* ============================================================
 *                             TX
 * ============================================================ */

DrvStatus_t GPS_Send(const uint8_t *data, uint16_t len)
{
    if (gps_huart == NULL)
        return DRV_ERR_NOT_INIT;
    if ((data == NULL) || (len == 0U))
        return DRV_ERR_PARAM;

    HAL_StatusTypeDef st = HAL_UART_Transmit(gps_huart, data, len, GPS_TX_TIMEOUT_MS);
    if (st == HAL_OK)
        stats.tx_frames++;
    else
        (void)Fault_Hal(FAULT_UART_GPS, st, HAL_UART_GetError(gps_huart));
    return Fault_FromHal(st);
}

const GPS_Stats_t *GPS_GetStats(void)
{
    return &stats;
}

/* ============================================================
 *                         UBX PARSER
 * ============================================================ */

static inline void ubx_ck_add(uint8_t b)
{
    ubx_ck_a = (uint8_t)(ubx_ck_a + b);
    ubx_ck_b = (uint8_t)(ubx_ck_b + ubx_ck_a);
}

static uint8_t ubx_parse_byte(uint8_t b)
{
    switch (ubx_state)
    {
    case UBX_ST_SYNC1:
        if (b == UBX_SYNC1)
            ubx_state = UBX_ST_SYNC2;
        break;

    case UBX_ST_SYNC2:
        if (b == UBX_SYNC2)
        {
            ubx_ck_a = 0U;
            ubx_ck_b = 0U;
            ubx_state = UBX_ST_CLASS;
        }
        else
        {
            ubx_state = (b == UBX_SYNC1) ? UBX_ST_SYNC2 : UBX_ST_SYNC1;
        }
        break;

    case UBX_ST_CLASS:
        ubx_rx.cls = b;
        ubx_ck_add(b);
        ubx_state = UBX_ST_ID;
        break;

    case UBX_ST_ID:
        ubx_rx.id = b;
        ubx_ck_add(b);
        ubx_state = UBX_ST_LEN1;
        break;

    case UBX_ST_LEN1:
        ubx_rx.len = b;
        ubx_ck_add(b);
        ubx_state = UBX_ST_LEN2;
        break;

    case UBX_ST_LEN2:
        ubx_rx.len |= (uint16_t)((uint16_t)b << 8);
        ubx_ck_add(b);
        if (ubx_rx.len > UBX_MAX_PAYLOAD)
        {
            stats.ubx_oversize++;
            Fault_Report(FAULT_GPS_PROTO, DRV_ERR_DATA, FAULT_DET_GPS_OVERSIZE);
            ubx_state = UBX_ST_SYNC1;
        }
        else
        {
            ubx_idx = 0U;
            ubx_state = (ubx_rx.len == 0U) ? UBX_ST_CK_A : UBX_ST_PAYLOAD;
        }
        break;

    case UBX_ST_PAYLOAD:
        ubx_rx.payload[ubx_idx++] = b;
        ubx_ck_add(b);
        if (ubx_idx >= ubx_rx.len)
            ubx_state = UBX_ST_CK_A;
        break;

    case UBX_ST_CK_A:
        ubx_rx_ck_a = b;
        ubx_state = UBX_ST_CK_B;
        break;

    case UBX_ST_CK_B:
        ubx_state = UBX_ST_SYNC1;
        if ((ubx_rx_ck_a == ubx_ck_a) && (b == ubx_ck_b))
        {
            stats.ubx_frames++;
            return 1U;
        }
        stats.ubx_ck_errors++;
        Fault_Report(FAULT_GPS_PROTO, DRV_ERR_DATA, FAULT_DET_GPS_CK);
        break;

    default:
        ubx_state = UBX_ST_SYNC1;
        break;
    }
    return 0U;
}

/* ============================================================
 *                           UBX TX
 * ============================================================ */

static DrvStatus_t ubx_send(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len)
{
    uint8_t frame[UBX_MAX_PAYLOAD + 8U];
    uint8_t ck_a = 0U;
    uint8_t ck_b = 0U;

    if (len > UBX_MAX_PAYLOAD)
        return DRV_ERR_PARAM;

    frame[0] = UBX_SYNC1;
    frame[1] = UBX_SYNC2;
    frame[2] = cls;
    frame[3] = id;
    frame[4] = (uint8_t)(len & 0xFFU);
    frame[5] = (uint8_t)(len >> 8);
    if (len > 0U)
        memcpy(&frame[6], payload, len);

    for (uint16_t i = 2U; i < (uint16_t)(6U + len); i++)
    {
        ck_a = (uint8_t)(ck_a + frame[i]);
        ck_b = (uint8_t)(ck_b + ck_a);
    }
    frame[6U + len] = ck_a;
    frame[7U + len] = ck_b;

    return GPS_Send(frame, (uint16_t)(len + 8U));
}

typedef struct {
    uint8_t  buf[UBX_MAX_PAYLOAD];
    uint16_t len;
} ValsetMsg_t;

static void valset_begin(ValsetMsg_t *m, uint8_t layers)
{
    m->buf[0] = 0x00U;
    m->buf[1] = layers;
    m->buf[2] = 0x00U;
    m->buf[3] = 0x00U;
    m->len = 4U;
}

static void valset_add(ValsetMsg_t *m, uint32_t key, uint32_t value, uint8_t size)
{
    if ((uint16_t)(m->len + 4U + size) > UBX_MAX_PAYLOAD)
        return;
    for (uint8_t i = 0U; i < 4U; i++)
        m->buf[m->len++] = (uint8_t)(key >> (8U * i));
    for (uint8_t i = 0U; i < size; i++)
        m->buf[m->len++] = (uint8_t)(value >> (8U * i));
}

/* ============================================================
 *                            ACK
 * ============================================================ */

static volatile GPS_AckResult_t ack_result = GPS_ACK_NONE;
static uint8_t ack_wait_cls = 0U;
static uint8_t ack_wait_id = 0U;

static GPS_Data_t *pvt_target = NULL;
static uint8_t pvt_new = 0U;
static uint32_t last_pvt_ms = 0U;

static inline uint16_t rd_u16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static inline uint32_t rd_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline int32_t rd_i32(const uint8_t *p) { return (int32_t)rd_u32(p); }

static void nav_pvt_decode(const uint8_t *p, GPS_Data_t *d)
{
    d->itow_ms    = rd_u32(&p[0]);
    d->fix_type   = p[20];
    d->fix_ok     = (uint8_t)(p[21] & 0x01U);
    d->num_sv     = p[23];
    d->lon_e7     = rd_i32(&p[24]);
    d->lat_e7     = rd_i32(&p[28]);
    d->hmsl_mm    = rd_i32(&p[36]);
    d->h_acc_mm   = rd_u32(&p[40]);
    d->v_acc_mm   = rd_u32(&p[44]);
    d->vel_n_mm_s = rd_i32(&p[48]);
    d->vel_e_mm_s = rd_i32(&p[52]);
    d->vel_d_mm_s = rd_i32(&p[56]);
    d->s_acc_mm_s = rd_u32(&p[68]);
    d->pdop_x100  = rd_u16(&p[76]);
    d->llh_valid  = (uint8_t)((rd_u16(&p[78]) & 0x0001U) == 0U);
    d->rx_tick    = HAL_GetTick();
    d->update_count++;
}

static inline float rd_f32(const uint8_t *p)
{
    uint32_t u = rd_u32(p);
    float f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

static void nav_cov_decode(const uint8_t *p, GPS_Data_t *d)
{
    d->cov_itow_ms   = rd_u32(&p[0]);
    d->pos_cov_valid = p[5];
    d->vel_cov_valid = p[6];
    for (uint8_t i = 0U; i < 6U; i++)
    {
        d->pos_cov[i] = rd_f32(&p[16U + 4U * i]);
        d->vel_cov[i] = rd_f32(&p[40U + 4U * i]);
    }
    d->cov_update_count++;
}

static void ubx_handle_frame(const GPS_UbxFrame_t *f)
{
    if ((f->cls == UBX_CLASS_NAV) && (f->id == UBX_ID_NAV_PVT) && (f->len == UBX_NAV_PVT_LEN))
    {
        stats.nav_pvt_frames++;
        last_pvt_ms = HAL_GetTick();
        if (pvt_target != NULL)
        {
            nav_pvt_decode(f->payload, pvt_target);
            pvt_new = 1U;
        }
        return;
    }

    if ((f->cls == UBX_CLASS_NAV) && (f->id == UBX_ID_NAV_COV) && (f->len == UBX_NAV_COV_LEN))
    {
        stats.nav_cov_frames++;
        if (pvt_target != NULL)
            nav_cov_decode(f->payload, pvt_target);
        return;
    }

    if ((f->cls == UBX_CLASS_ACK) && (f->len == 2U))
    {
        if (f->id == UBX_ID_ACK_ACK)
            stats.ack_count++;
        else if (f->id == UBX_ID_ACK_NAK)
        {
            stats.nak_count++;
            Fault_Report(FAULT_GPS_PROTO, DRV_ERR_NACK,
                         ((uint32_t)FAULT_DET_GPS_NAK << 16) | ((uint32_t)f->payload[0] << 8) | f->payload[1]);
        }

        if ((f->payload[0] == ack_wait_cls) && (f->payload[1] == ack_wait_id))
            ack_result = (f->id == UBX_ID_ACK_ACK) ? GPS_ACK_OK : GPS_ACK_NAK;
    }
}

static uint8_t ubx_pump(uint32_t timeout_ms, uint8_t wait_pvt)
{
    uint8_t chunk[64];
    uint32_t start = HAL_GetTick();
    uint32_t pvt_start = stats.nav_pvt_frames;

    while ((HAL_GetTick() - start) < timeout_ms)
    {
        Safety_KickWatchdog();
        uint16_t n = GPS_Read(chunk, sizeof(chunk));
        for (uint16_t i = 0U; i < n; i++)
        {
            if (ubx_parse_byte(chunk[i]) == 0U)
                continue;
            ubx_handle_frame(&ubx_rx);
            if ((wait_pvt == 0U) && (ack_result != GPS_ACK_NONE))
                return 1U;
            if ((wait_pvt != 0U) && (stats.nav_pvt_frames != pvt_start))
                return 1U;
        }
    }
    return 0U;
}

static GPS_AckResult_t ubx_wait_ack(uint32_t timeout_ms)
{
    (void)ubx_pump(timeout_ms, 0U);
    return ack_result;
}

static GPS_AckResult_t ubx_valset_send_wait(const ValsetMsg_t *m)
{
    for (uint8_t attempt = 0U; attempt < 3U; attempt++)
    {
        ack_wait_cls = UBX_CLASS_CFG;
        ack_wait_id = UBX_ID_CFG_VALSET;
        ack_result = GPS_ACK_NONE;

        if (ubx_send(UBX_CLASS_CFG, UBX_ID_CFG_VALSET, m->buf, m->len) != DRV_OK)
            continue;

        GPS_AckResult_t r = ubx_wait_ack(200U);
        if (r != GPS_ACK_NONE)
            return r;
    }
    return GPS_ACK_NONE;
}

/* ============================================================
 *                          RUNTIME
 * ============================================================ */

uint8_t GPS_Process(GPS_Data_t *out)
{
    uint8_t chunk[64];
    uint16_t n;

    if ((gps_huart == NULL) || (out == NULL))
        return 0U;

    pvt_target = out;
    pvt_new = 0U;

    while ((n = GPS_Read(chunk, sizeof(chunk))) > 0U)
    {
        for (uint16_t i = 0U; i < n; i++)
        {
            if (ubx_parse_byte(chunk[i]) != 0U)
                ubx_handle_frame(&ubx_rx);
        }
    }
    return pvt_new;
}

/* ============================================================
 *                           CONFIG
 * ============================================================ */

static GPS_RxConfig_t rx_cfg = {
    .meas_period_ms = GPS_MEAS_PERIOD_MS,
    .dynmodel       = GPS_DYNMODEL,
    .min_elev_deg   = GPS_MIN_ELEV_DEFAULT,
    .min_cno_dbhz   = GPS_MIN_CNO_DEFAULT,
    .gnss_mask      = GPS_GNSS_DEFAULT,
};

static GPS_AckResult_t gps_send_main_config(void)
{
    ValsetMsg_t m;

    valset_begin(&m, UBX_LAYER_RAM);
    valset_add(&m, CFG_UART1OUTPROT_UBX,         1U,                    1U);
    valset_add(&m, CFG_UART1OUTPROT_NMEA,        0U,                    1U);
    valset_add(&m, CFG_MSGOUT_UBX_NAV_PVT_UART1, 1U,                    1U);
    valset_add(&m, CFG_RATE_MEAS,                rx_cfg.meas_period_ms, 2U);
    valset_add(&m, CFG_NAVSPG_DYNMODEL,          rx_cfg.dynmodel,       1U);
    return ubx_valset_send_wait(&m);
}

static void gps_switch_baud(void)
{
    ValsetMsg_t m;

    valset_begin(&m, UBX_LAYER_RAM);
    valset_add(&m, CFG_UART1_BAUDRATE, GPS_TARGET_BAUD, 4U);
    (void)ubx_send(UBX_CLASS_CFG, UBX_ID_CFG_VALSET, m.buf, m.len);

    HAL_Delay(20U);
    (void)GPS_SetBaud(GPS_TARGET_BAUD);
}

static GPS_AckResult_t gps_save_flash(void)
{
    ValsetMsg_t m;

    valset_begin(&m, UBX_LAYER_FLASH);
    valset_add(&m, CFG_UART1OUTPROT_UBX,         1U,                    1U);
    valset_add(&m, CFG_UART1OUTPROT_NMEA,        0U,                    1U);
    valset_add(&m, CFG_MSGOUT_UBX_NAV_PVT_UART1, 1U,                    1U);
    valset_add(&m, CFG_MSGOUT_UBX_NAV_COV_UART1, GPS_NAV_COV_RATE,      1U);
    valset_add(&m, CFG_RATE_MEAS,                rx_cfg.meas_period_ms, 2U);
    valset_add(&m, CFG_NAVSPG_DYNMODEL,          rx_cfg.dynmodel,       1U);
    valset_add(&m, CFG_UART1_BAUDRATE,           GPS_TARGET_BAUD,       4U);
    return ubx_valset_send_wait(&m);
}

static uint8_t gnss_mask_known = 0U;
static uint8_t gnss_mask_applied = 0U;

static void valset_filter(ValsetMsg_t *m)
{
    valset_begin(m, UBX_LAYER_RAM);
    valset_add(m, CFG_NAVSPG_INFIL_MINELEV, (uint8_t)rx_cfg.min_elev_deg, 1U);
    valset_add(m, CFG_NAVSPG_INFIL_MINCNO,  rx_cfg.min_cno_dbhz,          1U);
}

static void valset_signal(ValsetMsg_t *m)
{
    static const struct { uint32_t key; uint8_t bit; } sig[] = {
        { CFG_SIGNAL_GPS_ENA,  GPS_GNSS_GPS  },
        { CFG_SIGNAL_SBAS_ENA, GPS_GNSS_SBAS },
        { CFG_SIGNAL_GAL_ENA,  GPS_GNSS_GAL  },
        { CFG_SIGNAL_BDS_ENA,  GPS_GNSS_BDS  },
        { CFG_SIGNAL_QZSS_ENA, GPS_GNSS_QZSS },
        { CFG_SIGNAL_GLO_ENA,  GPS_GNSS_GLO  },
    };

    valset_begin(m, UBX_LAYER_RAM);
    for (uint8_t i = 0U; i < (uint8_t)(sizeof(sig) / sizeof(sig[0])); i++)
        valset_add(m, sig[i].key, ((rx_cfg.gnss_mask & sig[i].bit) != 0U) ? 1U : 0U, 1U);
}

static DrvStatus_t gps_configure(void)
{
    static const uint32_t bauds[] = { GPS_TARGET_BAUD, GPS_DEFAULT_BAUD, GPS_LEGACY_BAUD };
    GPS_AckResult_t r = GPS_ACK_NONE;

    stats.found_baud = 0U;
    for (uint8_t i = 0U; i < (uint8_t)(sizeof(bauds) / sizeof(bauds[0])); i++)
    {
        if (GPS_SetBaud(bauds[i]) != DRV_OK)
            continue;
        r = gps_send_main_config();
        if (r == GPS_ACK_OK)
            stats.found_baud = bauds[i];
        if (r != GPS_ACK_NONE)
            break;
    }

    if ((r == GPS_ACK_OK) && (stats.found_baud != GPS_TARGET_BAUD))
    {
        stats.flash_save = gps_save_flash();
        gps_switch_baud();
    }

    if (r == GPS_ACK_NAK)
    {
        stats.init_result = GPS_INIT_NAK;
        return DRV_ERR_NACK;
    }
    if (r == GPS_ACK_NONE)
    {
        stats.init_result = GPS_INIT_NO_RESPONSE;
        return DRV_ERR_TIMEOUT;
    }

    if (ubx_pump(1000U, 1U) == 0U)
    {
        stats.init_result = GPS_INIT_NO_PVT;
        return DRV_ERR_STALE;
    }

    {
        ValsetMsg_t m;
        valset_begin(&m, UBX_LAYER_RAM);
        valset_add(&m, CFG_MSGOUT_UBX_NAV_COV_UART1, GPS_NAV_COV_RATE, 1U);
        stats.cov_cfg = ubx_valset_send_wait(&m);

        valset_filter(&m);
        (void)ubx_valset_send_wait(&m);

        if ((gnss_mask_known == 0U) || (gnss_mask_applied != rx_cfg.gnss_mask))
        {
            valset_signal(&m);
            gnss_mask_known = (uint8_t)(ubx_valset_send_wait(&m) == GPS_ACK_OK);
            gnss_mask_applied = rx_cfg.gnss_mask;
        }
    }

    stats.init_result = GPS_INIT_OK;
    return DRV_OK;
}

/* ============================================================
 *               CAU HINH LUC CHAY (lenh 'GC')
 * ============================================================ */

typedef enum {
    CFG_STEP_NONE = 0,
    CFG_STEP_MAIN,
    CFG_STEP_SIGNAL,
} CfgStep_t;

static CfgStep_t cfg_step = CFG_STEP_NONE;
static uint8_t  cfg_sent = 0U;
static uint8_t  cfg_tries = 0U;
static uint32_t cfg_sent_tick = 0U;
static GPS_CfgStatus_t cfg_status = GPS_CFG_IDLE;
static uint8_t  cfg_count = 0U;

static DrvStatus_t cfg_send_main(void)
{
    ValsetMsg_t m;

    valset_begin(&m, UBX_LAYER_RAM);
    valset_add(&m, CFG_RATE_MEAS,            rx_cfg.meas_period_ms,         2U);
    valset_add(&m, CFG_NAVSPG_DYNMODEL,      rx_cfg.dynmodel,               1U);
    valset_add(&m, CFG_NAVSPG_INFIL_MINELEV, (uint8_t)rx_cfg.min_elev_deg,  1U);
    valset_add(&m, CFG_NAVSPG_INFIL_MINCNO,  rx_cfg.min_cno_dbhz,           1U);
    return ubx_send(UBX_CLASS_CFG, UBX_ID_CFG_VALSET, m.buf, m.len);
}

static DrvStatus_t cfg_send_signal(void)
{
    ValsetMsg_t m;

    valset_signal(&m);
    return ubx_send(UBX_CLASS_CFG, UBX_ID_CFG_VALSET, m.buf, m.len);
}

static void cfg_finish(GPS_CfgStatus_t st)
{
    cfg_status = st;
    cfg_step = CFG_STEP_NONE;
    cfg_sent = 0U;
    if (st == GPS_CFG_OK)
        cfg_count++;
}

static void cfg_enter_step(CfgStep_t step)
{
    cfg_step = step;
    cfg_sent = 0U;
    cfg_tries = 0U;
}

uint8_t GPS_RequestConfig(const GPS_RxConfig_t *cfg)
{
    if (GPS_ConfigIsValid(cfg) == 0U)
        return 0U;

    rx_cfg = *cfg;
    cfg_status = GPS_CFG_PENDING;
    cfg_enter_step(CFG_STEP_MAIN);
    return 1U;
}

uint8_t GPS_ConfigIsValid(const GPS_RxConfig_t *cfg)
{
    if (cfg == NULL)
        return 0U;
    if ((cfg->meas_period_ms < GPS_MEAS_PERIOD_MIN_MS) ||
        (cfg->meas_period_ms > GPS_MEAS_PERIOD_MAX_MS))
        return 0U;
    if ((cfg->dynmodel == 1U) || (cfg->dynmodel > 12U))
        return 0U;
    if ((cfg->min_elev_deg < -90) || (cfg->min_elev_deg > 90))
        return 0U;
    if (cfg->min_cno_dbhz > 60U)
        return 0U;
    if (((cfg->gnss_mask & GPS_GNSS_GPS) == 0U) || ((cfg->gnss_mask & ~GPS_GNSS_ALL) != 0U))
        return 0U;
    return 1U;
}

void GPS_ServiceConfig(uint8_t allow_send)
{
    if (cfg_step == CFG_STEP_NONE)
        return;
    if ((allow_send == 0U) || (gps_huart == NULL))
    {
        cfg_finish(GPS_CFG_ABORTED);
        return;
    }

    if (cfg_sent != 0U)
    {
        if (ack_result == GPS_ACK_NAK)
        {
            cfg_finish((cfg_step == CFG_STEP_MAIN) ? GPS_CFG_NAK_MAIN : GPS_CFG_NAK_SIGNAL);
            return;
        }
        if (ack_result == GPS_ACK_OK)
        {
            if ((cfg_step == CFG_STEP_MAIN) &&
                ((gnss_mask_known == 0U) || (gnss_mask_applied != rx_cfg.gnss_mask)))
            {
                cfg_enter_step(CFG_STEP_SIGNAL);
            }
            else
            {
                if (cfg_step == CFG_STEP_SIGNAL)
                {
                    gnss_mask_known = 1U;
                    gnss_mask_applied = rx_cfg.gnss_mask;
                }
                cfg_finish(GPS_CFG_OK);
                return;
            }
        }
        else if ((HAL_GetTick() - cfg_sent_tick) < GPS_CFG_ACK_TIMEOUT_MS)
        {
            return;
        }
        else if (cfg_tries >= GPS_CFG_MAX_TRIES)
        {
            cfg_finish(GPS_CFG_TIMEOUT);
            return;
        }
        else
        {
            cfg_sent = 0U;
        }
    }

    ack_wait_cls = UBX_CLASS_CFG;
    ack_wait_id = UBX_ID_CFG_VALSET;
    ack_result = GPS_ACK_NONE;
    cfg_tries++;
    cfg_sent_tick = HAL_GetTick();
    cfg_sent = 1U;
    if (cfg_step == CFG_STEP_MAIN)
        (void)cfg_send_main();
    else
        (void)cfg_send_signal();
}

const GPS_RxConfig_t *GPS_GetConfig(void)
{
    return &rx_cfg;
}

GPS_CfgStatus_t GPS_GetConfigStatus(void)
{
    return cfg_status;
}

uint8_t GPS_GetConfigCount(void)
{
    return cfg_count;
}

/* ============================================================
 *                  DO LAI KHI MAT GPS (SAFETY)
 * ============================================================ */
void GPS_ServiceLink(uint8_t allow)
{
    static uint32_t seen_activity = 0U;
    static uint32_t last_try_ms = 0U;
    const uint32_t now = HAL_GetTick();
    const uint32_t activity = stats.rx_bytes + stats.uart_errors;
    const uint8_t active = (uint8_t)(activity != seen_activity);

    seen_activity = activity;
    if ((gps_huart == NULL) || (cfg_step != CFG_STEP_NONE))
        return;
    if ((now - last_pvt_ms) < GPS_RELINK_NO_PVT_MS)
        return;
    if ((allow == 0U) || (active == 0U))
        return;
    if ((last_try_ms != 0U) && ((now - last_try_ms) < GPS_RELINK_RETRY_MS))
        return;

    last_try_ms = now;
    stats.relink_count++;
    Fault_Report(FAULT_GPS_LINK, DRV_ERR_STALE, now - last_pvt_ms);
    (void)gps_configure();
    seen_activity = stats.rx_bytes + stats.uart_errors;
}
