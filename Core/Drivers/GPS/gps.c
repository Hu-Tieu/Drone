#include "gps.h"
#include "usart.h"
#include "controller_scheduler.h"
#include <string.h>

static UART_HandleTypeDef *gps_huart = NULL;

static uint8_t gps_rx_buf[GPS_RX_BUFFER_SIZE];

/* Vi tri DMA da ghi toi (0..SIZE-1), cap nhat trong RxEvent. */
static volatile uint16_t rx_dma_pos = 0U;
/* Vi tri GPS_Read() da doc toi. */
static uint16_t rx_read_pos = 0U;
/* Dem tong byte ghi / doc (32 bit, tran so tu xu ly bang phep tru) de phat hien ghi de. */
static volatile uint32_t rx_total_written = 0U;
static uint32_t rx_total_read = 0U;

static GPS_Stats_t stats;

/* Parser UBX (state machine, nhan tung byte) */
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

/* ================= RX ================= */

static HAL_StatusTypeDef gps_start_rx(void)
{
    HAL_StatusTypeDef st;

    rx_dma_pos = 0U;
    rx_read_pos = 0U;
    rx_total_written = 0U;
    rx_total_read = 0U;

    st = HAL_UARTEx_ReceiveToIdle_DMA(gps_huart, gps_rx_buf, GPS_RX_BUFFER_SIZE);
    return st;
}

static HAL_StatusTypeDef gps_configure(void);

HAL_StatusTypeDef GPS_Init(UART_HandleTypeDef *huart)
{
    if (huart == NULL)
        return HAL_ERROR;

    gps_huart = huart;
    memset(&stats, 0, sizeof(stats));
    ubx_state = UBX_ST_SYNC1;

    if (GPS_SetBaud(GPS_DEFAULT_BAUD) != HAL_OK)
        return HAL_ERROR;

    return gps_configure();
}

HAL_StatusTypeDef GPS_SetBaud(uint32_t baud)
{
    if (gps_huart == NULL)
        return HAL_ERROR;

    (void)HAL_UART_Abort(gps_huart);

    gps_huart->Init.BaudRate = baud;
    if (HAL_UART_Init(gps_huart) != HAL_OK)
        return HAL_ERROR;

    stats.baud = baud;
    ubx_state = UBX_ST_SYNC1;   /* bo khung dang parse do o baud cu */

    return gps_start_rx();
}

/* Goi tu ngat: IDLE line, half transfer, transfer complete.
 * Size = vi tri DMA hien tai trong buffer (circular: 1..SIZE). */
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
        /* bao main loop co byte moi -> handle_gps -> GPS_Process() */
        Scheduler_SetFlagFromISR(FLAG_GPS);
    }
}

/* Loi UART o che do DMA (overrun...) -> HAL da dung RX, khoi dong lai.
 * Chi xu ly USART1; UART5 (iBUS) khong dung callback nay. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if ((gps_huart == NULL) || (huart != gps_huart))
        return;

    stats.uart_errors++;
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

    /* DMA da quay qua vong cho chua doc -> mat du lieu cu, nhay toi vi tri moi nhat */
    if (pending > GPS_RX_BUFFER_SIZE)
    {
        stats.rx_overflow += pending - GPS_RX_BUFFER_SIZE;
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

/* ================= TX ================= */

HAL_StatusTypeDef GPS_Send(const uint8_t *data, uint16_t len)
{
    if ((gps_huart == NULL) || (data == NULL) || (len == 0U))
        return HAL_ERROR;

    HAL_StatusTypeDef st = HAL_UART_Transmit(gps_huart, data, len, GPS_TX_TIMEOUT_MS);
    if (st == HAL_OK)
        stats.tx_frames++;
    return st;
}

const GPS_Stats_t *GPS_GetStats(void)
{
    return &stats;
}

/* ================= UBX PARSER ================= */

static inline void ubx_ck_add(uint8_t b)
{
    ubx_ck_a = (uint8_t)(ubx_ck_a + b);
    ubx_ck_b = (uint8_t)(ubx_ck_b + ubx_ck_a);
}

/* Tra ve 1 khi ubx_rx vua nhan du 1 khung dung checksum. */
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
            /* B5 B5 62: byte nay co the la SYNC1 moi */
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
        break;

    default:
        ubx_state = UBX_ST_SYNC1;
        break;
    }
    return 0U;
}

/* ================= UBX TX ================= */

static HAL_StatusTypeDef ubx_send(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len)
{
    uint8_t frame[UBX_MAX_PAYLOAD + 8U];
    uint8_t ck_a = 0U;
    uint8_t ck_b = 0U;

    if (len > UBX_MAX_PAYLOAD)
        return HAL_ERROR;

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

/* CFG-VALSET payload: version(0) | layers | reserved[2] | (key U4 LE + value)... */
typedef struct {
    uint8_t  buf[UBX_MAX_PAYLOAD];
    uint16_t len;
} ValsetMsg_t;

static void valset_begin(ValsetMsg_t *m, uint8_t layers)
{
    m->buf[0] = 0x00U;    /* version */
    m->buf[1] = layers;
    m->buf[2] = 0x00U;
    m->buf[3] = 0x00U;
    m->len = 4U;
}

/* size = so byte cua value (1, 2, 4) theo kieu cua key trong tai lieu */
static void valset_add(ValsetMsg_t *m, uint32_t key, uint32_t value, uint8_t size)
{
    if ((uint16_t)(m->len + 4U + size) > UBX_MAX_PAYLOAD)
        return;
    for (uint8_t i = 0U; i < 4U; i++)
        m->buf[m->len++] = (uint8_t)(key >> (8U * i));
    for (uint8_t i = 0U; i < size; i++)
        m->buf[m->len++] = (uint8_t)(value >> (8U * i));
}

/* ================= ACK ================= */

static volatile GPS_AckResult_t ack_result = GPS_ACK_NONE;
static uint8_t ack_wait_cls = 0U;
static uint8_t ack_wait_id = 0U;

/* NULL luc init (chi dem), tro vao sys->sensor.gps khi GPS_Process() chay */
static GPS_Data_t *pvt_target = NULL;
static uint8_t pvt_new = 0U;

/* Doc so nguyen little-endian tu payload */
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

static void ubx_handle_frame(const GPS_UbxFrame_t *f)
{
    if ((f->cls == UBX_CLASS_NAV) && (f->id == UBX_ID_NAV_PVT) && (f->len == UBX_NAV_PVT_LEN))
    {
        stats.nav_pvt_frames++;
        if (pvt_target != NULL)
        {
            nav_pvt_decode(f->payload, pvt_target);
            pvt_new = 1U;
        }
        return;
    }

    if ((f->cls == UBX_CLASS_ACK) && (f->len == 2U))
    {
        if (f->id == UBX_ID_ACK_ACK)
            stats.ack_count++;
        else if (f->id == UBX_ID_ACK_NAK)
            stats.nak_count++;

        if ((f->payload[0] == ack_wait_cls) && (f->payload[1] == ack_wait_id))
            ack_result = (f->id == UBX_ID_ACK_ACK) ? GPS_ACK_OK : GPS_ACK_NAK;
    }
}

/* Doc + parse trong toi da timeout_ms. Dung som khi:
 *   - wait_pvt = 0: co ACK/NAK cho (ack_wait_cls, ack_wait_id)
 *   - wait_pvt = 1: nhan duoc 1 khung NAV-PVT
 * Blocking, chi dung luc init. Tra ve 1 neu dat dieu kien. */
static uint8_t ubx_pump(uint32_t timeout_ms, uint8_t wait_pvt)
{
    uint8_t chunk[64];
    uint32_t start = HAL_GetTick();
    uint32_t pvt_start = stats.nav_pvt_frames;

    while ((HAL_GetTick() - start) < timeout_ms)
    {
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

        if (ubx_send(UBX_CLASS_CFG, UBX_ID_CFG_VALSET, m->buf, m->len) != HAL_OK)
            continue;

        GPS_AckResult_t r = ubx_wait_ack(200U);
        if (r != GPS_ACK_NONE)
            return r;
    }
    return GPS_ACK_NONE;
}

/* ================= RUNTIME ================= */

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

/* ================= CONFIG ================= */

/* Lenh cau hinh chinh (RAM): chi UBX, tat NMEA, bat NAV-PVT, 10 Hz, airborne. */
static GPS_AckResult_t gps_send_main_config(void)
{
    ValsetMsg_t m;

    valset_begin(&m, UBX_LAYER_RAM);
    valset_add(&m, CFG_UART1OUTPROT_UBX,         1U,                 1U);
    valset_add(&m, CFG_UART1OUTPROT_NMEA,        0U,                 1U);
    valset_add(&m, CFG_MSGOUT_UBX_NAV_PVT_UART1, 1U,                 1U);
    valset_add(&m, CFG_RATE_MEAS,                GPS_MEAS_PERIOD_MS, 2U);
    valset_add(&m, CFG_NAVSPG_DYNMODEL,          GPS_DYNMODEL,       1U);
    return ubx_valset_send_wait(&m);
}

/* Doi baud GPS sang GPS_TARGET_BAUD roi STM32 doi theo.
 * GPS doi baud ngay sau lenh nen ACK co the bi mat -> khong cho ACK,
 * kiem tra bang cach nhan duoc NAV-PVT o baud moi. */
static void gps_switch_baud(void)
{
    ValsetMsg_t m;

    valset_begin(&m, UBX_LAYER_RAM);
    valset_add(&m, CFG_UART1_BAUDRATE, GPS_TARGET_BAUD, 4U);
    (void)ubx_send(UBX_CLASS_CFG, UBX_ID_CFG_VALSET, m.buf, m.len);

    HAL_Delay(20U);   /* cho GPS xu ly lenh + doi UART */
    (void)GPS_SetBaud(GPS_TARGET_BAUD);
}

/* BUOC 3:
 *   1. Thu o 38400 (GPS vua cap nguon). ACK -> gui doi baud -> 115200.
 *   2. Khong ACK -> co the GPS van con cau hinh cu (chi reset STM32,
 *      GPS khong mat nguon) -> thu o 115200, gui lai cau hinh chinh.
 *   3. Xac nhan: nhan duoc NAV-PVT o 115200. */
static HAL_StatusTypeDef gps_configure(void)
{
    GPS_AckResult_t r;

    r = gps_send_main_config();
    if (r == GPS_ACK_OK)
    {
        stats.found_baud = GPS_DEFAULT_BAUD;
        gps_switch_baud();
    }
    else if (r == GPS_ACK_NONE)
    {
        (void)GPS_SetBaud(GPS_TARGET_BAUD);
        r = gps_send_main_config();
        if (r == GPS_ACK_OK)
            stats.found_baud = GPS_TARGET_BAUD;
    }

    if (r == GPS_ACK_NAK)
    {
        stats.init_result = GPS_INIT_NAK;
        return HAL_ERROR;
    }
    if (r == GPS_ACK_NONE)
    {
        stats.init_result = GPS_INIT_NO_RESPONSE;
        return HAL_ERROR;
    }

    /* 10 Hz -> 1 khung moi 100 ms; cho rong 1 s */
    if (ubx_pump(1000U, 1U) == 0U)
    {
        stats.init_result = GPS_INIT_NO_PVT;
        return HAL_ERROR;
    }

    stats.init_result = GPS_INIT_OK;
    return HAL_OK;
}
