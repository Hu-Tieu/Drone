#ifndef DRIVERS_GPS_H_
#define DRIVERS_GPS_H_

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include "5_Supervisor/fault_report.h"

#define GPS_RX_BUFFER_SIZE   2048U
#define GPS_DEFAULT_BAUD     38400U
#define GPS_TARGET_BAUD      921600U
#define GPS_LEGACY_BAUD      115200U
#define GPS_RELINK_NO_PVT_MS 3000U
#define GPS_RELINK_RETRY_MS  10000U
#define GPS_MEAS_PERIOD_MS   200U
#define GPS_DYNMODEL         7U
#define GPS_TX_TIMEOUT_MS    100U

/* ============================================================
 *                            UBX
 * ============================================================ */
#define UBX_SYNC1            0xB5U
#define UBX_SYNC2            0x62U
#define UBX_MAX_PAYLOAD      100U

#define UBX_CLASS_NAV        0x01U
#define UBX_ID_NAV_PVT       0x07U
#define UBX_NAV_PVT_LEN      92U
#define UBX_ID_NAV_COV       0x36U
#define UBX_NAV_COV_LEN      64U
#define UBX_CLASS_ACK        0x05U
#define UBX_ID_ACK_ACK       0x01U
#define UBX_ID_ACK_NAK       0x00U
#define UBX_CLASS_CFG        0x06U
#define UBX_ID_CFG_VALSET    0x8AU

#define UBX_LAYER_RAM        0x01U
#define UBX_LAYER_BBR        0x02U
#define UBX_LAYER_FLASH      0x04U

#define CFG_UART1OUTPROT_UBX          0x10740001UL
#define CFG_UART1OUTPROT_NMEA         0x10740002UL
#define CFG_MSGOUT_UBX_NAV_PVT_UART1  0x20910007UL
#define CFG_MSGOUT_UBX_NAV_COV_UART1  0x20910084UL
#define GPS_NAV_COV_RATE              1U
#define CFG_RATE_MEAS                 0x30210001UL
#define CFG_NAVSPG_DYNMODEL           0x20110021UL
#define CFG_UART1_BAUDRATE            0x40520001UL
#define CFG_NAVSPG_INFIL_MINCNO       0x201100a3UL
#define CFG_NAVSPG_INFIL_MINELEV      0x201100a4UL
#define CFG_SIGNAL_GPS_ENA            0x1031001fUL
#define CFG_SIGNAL_SBAS_ENA           0x10310020UL
#define CFG_SIGNAL_GAL_ENA            0x10310021UL
#define CFG_SIGNAL_BDS_ENA            0x10310022UL
#define CFG_SIGNAL_QZSS_ENA           0x10310024UL
#define CFG_SIGNAL_GLO_ENA            0x10310025UL

/* ============================================================
 *        CAU HINH RECEIVER LUC CHAY (lenh 'GC' tu PC)
 * ============================================================ */
#define GPS_GNSS_GPS         0x01U
#define GPS_GNSS_SBAS        0x02U
#define GPS_GNSS_GAL         0x04U
#define GPS_GNSS_BDS         0x08U
#define GPS_GNSS_QZSS        0x10U
#define GPS_GNSS_GLO         0x20U
#define GPS_GNSS_ALL         0x3FU
#define GPS_GNSS_DEFAULT     (GPS_GNSS_GPS | GPS_GNSS_SBAS | GPS_GNSS_GAL | GPS_GNSS_BDS | GPS_GNSS_QZSS)
#define GPS_MIN_ELEV_DEFAULT 10
#define GPS_MIN_CNO_DEFAULT  10U
#define GPS_MEAS_PERIOD_MIN_MS  40U
#define GPS_MEAS_PERIOD_MAX_MS  1000U
#define GPS_CFG_ACK_TIMEOUT_MS  300U
#define GPS_CFG_MAX_TRIES       3U

typedef struct {
    uint16_t meas_period_ms;
    uint8_t  dynmodel;
    int8_t   min_elev_deg;
    uint8_t  min_cno_dbhz;
    uint8_t  gnss_mask;
} GPS_RxConfig_t;

typedef enum {
    GPS_CFG_IDLE = 0,
    GPS_CFG_PENDING,
    GPS_CFG_OK,
    GPS_CFG_NAK_MAIN,
    GPS_CFG_NAK_SIGNAL,
    GPS_CFG_TIMEOUT,
    GPS_CFG_ABORTED,
} GPS_CfgStatus_t;

typedef enum {
    GPS_ACK_NONE = 0,
    GPS_ACK_OK,
    GPS_ACK_NAK,
} GPS_AckResult_t;

typedef enum {
    GPS_INIT_NOT_RUN = 0,
    GPS_INIT_NO_RESPONSE,
    GPS_INIT_NAK,
    GPS_INIT_NO_PVT,
    GPS_INIT_OK,
} GPS_InitResult_t;

typedef struct {
    uint8_t  cls;
    uint8_t  id;
    uint16_t len;
    uint8_t  payload[UBX_MAX_PAYLOAD];
} GPS_UbxFrame_t;

typedef struct {
    uint32_t itow_ms;
    uint8_t  fix_type;
    uint8_t  fix_ok;
    uint8_t  num_sv;
    uint8_t  llh_valid;
    int32_t  lon_e7;
    int32_t  lat_e7;
    int32_t  hmsl_mm;
    uint32_t h_acc_mm;
    uint32_t v_acc_mm;
    int32_t  vel_n_mm_s;
    int32_t  vel_e_mm_s;
    int32_t  vel_d_mm_s;
    uint32_t s_acc_mm_s;
    uint16_t pdop_x100;
    uint32_t rx_tick;
    uint32_t update_count;

    uint32_t cov_itow_ms;
    uint8_t  pos_cov_valid;
    uint8_t  vel_cov_valid;
    float    pos_cov[6];
    float    vel_cov[6];
    uint32_t cov_update_count;
} GPS_Data_t;

typedef struct {
    uint32_t rx_bytes;
    uint32_t rx_events;
    uint32_t rx_overflow;
    uint32_t uart_errors;
    uint32_t tx_frames;
    uint32_t last_rx_tick;
    uint32_t ubx_frames;
    uint32_t ubx_ck_errors;
    uint32_t ubx_oversize;
    uint32_t ack_count;
    uint32_t nak_count;
    uint32_t nav_pvt_frames;
    uint32_t nav_cov_frames;
    GPS_AckResult_t cov_cfg;
    uint32_t baud;
    uint32_t found_baud;
    GPS_InitResult_t init_result;
    GPS_AckResult_t flash_save;
    uint32_t relink_count;
} GPS_Stats_t;

DrvStatus_t GPS_Init(UART_HandleTypeDef *huart);

DrvStatus_t GPS_SetBaud(uint32_t baud);

uint16_t GPS_Available(void);

uint16_t GPS_Read(uint8_t *dst, uint16_t max);

uint8_t GPS_Process(GPS_Data_t *out);

DrvStatus_t GPS_Send(const uint8_t *data, uint16_t len);

const GPS_Stats_t *GPS_GetStats(void);

uint8_t GPS_RequestConfig(const GPS_RxConfig_t *cfg);
uint8_t GPS_ConfigIsValid(const GPS_RxConfig_t *cfg);

void GPS_ServiceConfig(uint8_t allow_send);
void GPS_ServiceLink(uint8_t allow);

const GPS_RxConfig_t *GPS_GetConfig(void);
GPS_CfgStatus_t GPS_GetConfigStatus(void);
uint8_t GPS_GetConfigCount(void);

#endif
