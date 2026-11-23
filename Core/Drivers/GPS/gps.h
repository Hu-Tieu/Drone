#ifndef DRIVERS_GPS_H_
#define DRIVERS_GPS_H_

#include "stm32f4xx_hal.h"
#include <stdint.h>

/* GPS u-blox M10 - USART1 (PB6 TX / PB7 RX)
 *
 * BUOC 1: lop UART
 *   RX: DMA circular + ngat IDLE/HT/TC (HAL_UARTEx_ReceiveToIdle_DMA).
 *       Buffer DMA chinh la ring buffer; GPS_Read() lay byte ra theo thu tu.
 *   TX: blocking - chi dung khi cau hinh GPS luc khoi dong (khong gui gi khi bay).
 *
 * BUOC 2: khung UBX + CFG-VALSET + cho ACK
 *   Khung: B5 62 | class | id | len (LE16) | payload | CK_A CK_B
 *   Checksum: Fletcher 8 bit tinh tren class..payload.
 *   Byte khong thuoc khung UBX (vd NMEA text) bi bo qua.
 *
 * BUOC 3: cau hinh luc khoi dong (ghi RAM -> mat nguon GPS thi lam lai)
 *   Tat NMEA, bat NAV-PVT, 10 Hz, dynmodel AIR2, doi baud 38400 -> 115200.
 *   Neu chi reset STM32 (GPS van giu cau hinh cu o 115200) -> tu thu 115200.
 */

#define GPS_RX_BUFFER_SIZE   1024U   /* ~89 ms du lieu o 115200 baud */
/* Baud mac dinh cua M10 khi moi cap nguon (chua cau hinh) */
#define GPS_DEFAULT_BAUD     38400U
/* Baud sau khi cau hinh */
#define GPS_TARGET_BAUD      115200U
#define GPS_MEAS_PERIOD_MS   100U    /* 10 Hz */
#define GPS_DYNMODEL         7U      /* AIR2: airborne < 2g */
#define GPS_TX_TIMEOUT_MS    100U

/* ================= UBX ================= */
#define UBX_SYNC1            0xB5U
#define UBX_SYNC2            0x62U
#define UBX_MAX_PAYLOAD      100U    /* NAV-PVT = 92 byte; khung dai hon bi bo */

#define UBX_CLASS_NAV        0x01U
#define UBX_ID_NAV_PVT       0x07U
#define UBX_NAV_PVT_LEN      92U
#define UBX_CLASS_ACK        0x05U
#define UBX_ID_ACK_ACK       0x01U
#define UBX_ID_ACK_NAK       0x00U
#define UBX_CLASS_CFG        0x06U
#define UBX_ID_CFG_VALSET    0x8AU

/* CFG-VALSET layers (bitmask) */
#define UBX_LAYER_RAM        0x01U
#define UBX_LAYER_BBR        0x02U
#define UBX_LAYER_FLASH      0x04U

/* Configuration keys (M10 SPG 5.30) - doi chieu voi tai lieu Interface Description */
#define CFG_UART1OUTPROT_UBX          0x10740001UL   /* L  : output UBX tren UART1 */
#define CFG_UART1OUTPROT_NMEA         0x10740002UL   /* L  : output NMEA tren UART1 */
#define CFG_MSGOUT_UBX_NAV_PVT_UART1  0x20910007UL   /* U1 : NAV-PVT moi N chu ky do */
#define CFG_RATE_MEAS                 0x30210001UL   /* U2 : chu ky do [ms] */
#define CFG_NAVSPG_DYNMODEL           0x20110021UL   /* E1 : dynamic model */
#define CFG_UART1_BAUDRATE            0x40520001UL   /* U4 : baud UART1 */

typedef enum {
    GPS_ACK_NONE = 0,   /* chua gui / het thoi gian cho */
    GPS_ACK_OK,         /* ACK-ACK */
    GPS_ACK_NAK,        /* ACK-NAK: GPS tu choi lenh */
} GPS_AckResult_t;

typedef enum {
    GPS_INIT_NOT_RUN = 0,
    GPS_INIT_NO_RESPONSE,   /* khong ACK o ca 38400 va 115200 -> kiem tra day TX */
    GPS_INIT_NAK,           /* GPS tu choi cau hinh -> key/gia tri sai */
    GPS_INIT_NO_PVT,        /* da ACK nhung khong thay NAV-PVT o 115200 */
    GPS_INIT_OK,
} GPS_InitResult_t;

typedef struct {
    uint8_t  cls;
    uint8_t  id;
    uint16_t len;
    uint8_t  payload[UBX_MAX_PAYLOAD];
} GPS_UbxFrame_t;

/* BUOC 4: du lieu lay tu NAV-PVT, giu nguyen don vi goc cua u-blox.
 * lat/lon de int32 (1e-7 deg ~ 1 cm); doi sang float se mat ~1 m. */
typedef struct {
    uint32_t itow_ms;       /* [0]  GPS time of week */
    uint8_t  fix_type;      /* [20] 0 no, 1 DR, 2 2D, 3 3D, 4 GNSS+DR, 5 time only */
    uint8_t  fix_ok;        /* [21] bit0 gnssFixOK */
    uint8_t  num_sv;        /* [23] so ve tinh dung trong nghiem */
    uint8_t  llh_valid;     /* [78] !invalidLlh */
    int32_t  lon_e7;        /* [24] 1e-7 deg */
    int32_t  lat_e7;        /* [28] 1e-7 deg */
    int32_t  hmsl_mm;       /* [36] do cao so voi muc nuoc bien */
    uint32_t h_acc_mm;      /* [40] sai so ngang uoc luong */
    uint32_t v_acc_mm;      /* [44] sai so dung uoc luong */
    int32_t  vel_n_mm_s;    /* [48] */
    int32_t  vel_e_mm_s;    /* [52] */
    int32_t  vel_d_mm_s;    /* [56] */
    uint32_t s_acc_mm_s;    /* [68] sai so van toc uoc luong */
    uint16_t pdop_x100;     /* [76] 0.01 */
    uint32_t rx_tick;       /* HAL_GetTick() luc giai ma khung nay */
    uint32_t update_count;  /* so khung NAV-PVT da giai ma */
} GPS_Data_t;

typedef struct {
    /* UART */
    uint32_t rx_bytes;      /* tong so byte DMA da nhan */
    uint32_t rx_events;     /* so lan RxEvent (IDLE / half / full) */
    uint32_t rx_overflow;   /* so byte bi DMA ghi de truoc khi GPS_Read() kip doc */
    uint32_t uart_errors;   /* so lan loi UART (overrun / framing / noise) -> da restart RX */
    uint32_t tx_frames;     /* so lan gui TX thanh cong */
    uint32_t last_rx_tick;  /* HAL_GetTick() lan cuoi nhan byte */
    /* UBX */
    uint32_t ubx_frames;    /* khung UBX dung checksum */
    uint32_t ubx_ck_errors; /* khung sai checksum */
    uint32_t ubx_oversize;  /* khung dai hon UBX_MAX_PAYLOAD (bo qua) */
    uint32_t ack_count;
    uint32_t nak_count;
    uint32_t nav_pvt_frames;      /* so khung NAV-PVT hop le */
    /* Cau hinh */
    uint32_t baud;                /* baud STM32 dang dung */
    uint32_t found_baud;          /* baud GPS tra loi luc init (38400 / 115200) */
    GPS_InitResult_t init_result;
} GPS_Stats_t;

/* Dat USART1 ve GPS_DEFAULT_BAUD, khoi dong RX DMA, gui cau hinh va cho ACK.
 * Goi 1 lan sau MX_USART1_UART_Init() (baud trong CubeMX khong quan trong).
 * Blocking toi da vai tram ms. */
HAL_StatusTypeDef GPS_Init(UART_HandleTypeDef *huart);

/* Doi baud (dung cho do baud / chuyen 38400 -> 115200). Restart RX, xoa du lieu cu. */
HAL_StatusTypeDef GPS_SetBaud(uint32_t baud);

/* So byte dang cho doc trong ring buffer. */
uint16_t GPS_Available(void);

/* Lay toi da max byte ra dst. Tra ve so byte thuc te lay duoc. */
uint16_t GPS_Read(uint8_t *dst, uint16_t max);

/* BUOC 4/5: goi tu scheduler (FLAG_GPS). Doc het byte dang cho, parse UBX,
 * NAV-PVT moi -> ghi vao out. Tra ve 1 neu co it nhat 1 NAV-PVT moi. */
uint8_t GPS_Process(GPS_Data_t *out);

/* Gui len GPS (blocking, toi da GPS_TX_TIMEOUT_MS). Chi goi luc init. */
HAL_StatusTypeDef GPS_Send(const uint8_t *data, uint16_t len);

const GPS_Stats_t *GPS_GetStats(void);

#endif /* DRIVERS_GPS_H_ */
