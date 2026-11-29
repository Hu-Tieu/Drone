#ifndef DRIVERS_SENSOR_IMU_H_
#define DRIVERS_SENSOR_IMU_H_

#include <stdint.h>
#include <stddef.h>
#include "main.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

/* ============================================================
 * ===================== BMM150 TRIM ==========================
 * ============================================================*/
typedef struct {
    int8_t dig_x1, dig_y1, dig_x2, dig_y2;
    uint16_t dig_z1;
    int16_t dig_z2, dig_z3, dig_z4;
    uint16_t dig_xyz1;
    int8_t dig_xy2;
    uint8_t dig_xy1;    /* Bosch: uint8 (int8 sai dau khi > 127) */
} BMM150_TrimData;

/* ============================================================
 * ===================== BMP388 CALIB =========================
 * ============================================================*/
typedef struct {
    float par_t1, par_t2, par_t3;
    float par_p1, par_p2, par_p3, par_p4, par_p5, par_p6;
    float par_p7, par_p8, par_p9, par_p10, par_p11;
} BMP388_Calib;
typedef struct
{
    float ax;
    float ay;
    float az;

    float gx;
    float gy;
    float gz;

    float mx;
    float my;
    float mz;

    /* Estimated gravity magnitude [m/s^2] computed during calibration */
    float g_est;

    /* Timebase_Cycles() luc bat dau doc mau gyro nay (DMA start).
     * dt giua 2 mau = Timebase_ElapsedS(t_cyc, t_cyc_truoc). */
    uint32_t t_cyc;

    /* Nhiet do chip BMX160 [degC], cap nhat ~1 Hz (giu gia tri cu giua cac lan) */
    float temp_c;
    /* So lan cap nhat temp_c (de biet mau nao co nhiet moi) */
    uint16_t temp_seq;

} IMU_Data_t;
typedef struct
{
    float pressure;      // Pa
    float temperature;   // °C
    uint16_t seq;        // tang moi lan doc xong (DMA) co du lieu MOI (khac lan truoc)
} Baro_Data_t;

/* ============================================================
 * ===================== BMX160 STRUCT ========================
 * ============================================================*/
typedef struct {
    BMM150_TrimData trim;
} BMX160_t;

typedef struct {
    BMP388_Calib calib;
} BMP388_t;




/*****************************************************
 *                 BMP388 DEFINITIONS
 *****************************************************/
#define BMP388_ADDRESS                  (0x76 << 1)

/* Register Map */
#define BMP388_REG_CHIP_ID              0x00
#define BMP388_REG_DATA                 0x04
#define BMP388_REG_IF_CONF              0x1A
#define BMP388_REG_PWR_CTRL             0x1B
#define BMP388_REG_OSR                  0x1C
#define BMP388_REG_ODR                  0x1D
#define BMP388_REG_CONFIG               0x1F
#define BMP388_REG_CALIB_DATA           0x31
#define BMP388_REG_CMD                  0x7E

/* Default Configuration Values */
#define BMP388_REG_PWR_CTRL_VALUE       0x33
#define BMP388_REG_OSR_VALUE            0x03    // teamperature oversampling x1, pressure oversampling x8
#define BMP388_REG_ODR_VALUE            0x02    // 50 Hz
#define BMP388_REG_CONFIG_VALUE         0x02    // iir_filter (bit 3:1) = 1 -> he so IIR 1 (he so 3 la 0x04, tat la 0x00)



/*****************************************************
 *                 BMM150 DEFINITIONS
 *****************************************************/
/* Overflow Values */
#define BMM150_XYAXES_FLIP_OVERFLOW_ADCVAL   ((int16_t)(-4096))
#define BMM150_ZAXIS_HALL_OVERFLOW_ADCVAL    ((int16_t)(-16384))

/* Saturation Limits (Z-Axis, µT scale) */
#define BMM150_OVERFLOW_ADCVAL_XYAXES_FLIP   INT16_C(-4096)
#define BMM150_OVERFLOW_ADCVAL_ZAXIS_HALL    INT16_C(-16384)
#define BMM150_OVERFLOW_OUTPUT               INT16_C(-32768)
#define BMM150_NEGATIVE_SATURATION_Z         INT16_C(-32767)
#define BMM150_POSITIVE_SATURATION_Z         INT16_C(32767)
#define BMM150_OVERFLOW_OUTPUT_FLOAT         0.0f

/*****************************************************
 *                 BMX160 DEFINITIONS
 *****************************************************/
#define BMX160_ADDRESS                  (0x68 << 1)
#define BMX160_REG_CHIP_ID 0x00
/* Data Registers */
/* ================= MAG ================= */
#define BMX160_REG_MAG_DATA_0        0x04
#define BMX160_MAG_LEN               8

/* ================= GYRO ================= */
#define BMX160_REG_GYRO_DATA_0       0x0C
#define BMX160_GYRO_LEN              6

/* ================= ACCEL ================= */
#define BMX160_REG_ACCEL_DATA_0      0x12
#define BMX160_ACCEL_LEN             6

/* ================= TEMPERATURE =================
 * int16, 0 = 23 degC, 1 LSB = 1/512 K, 0x8000 = khong hop le.
 * Doc ~1 Hz bang cach keo dai 1 frame gyro+accel tu 0x0C toi 0x21. */
#define BMX160_REG_TEMP_0            0x20
#define BMX160_TEMP_FRAME_LEN        (BMX160_REG_TEMP_0 + 2 - BMX160_REG_GYRO_DATA_0)  /* 22 */
#define BMX160_TEMP_EVERY_N_ACCEL    128U    /* frame gyro+accel thu N -> kem nhiet (~1.4 Hz) */
/* Number of accel samples to average during calibration */
#define ACCEL_CALIB_SAMPLES 200
/* Configuration Registers */
#define BMX160_REG_ACCEL_CONFIG         0x40
#define BMX160_REG_ACCEL_RANGE          0x41
#define BMX160_REG_GYRO_CONFIG          0x42
#define BMX160_REG_GYRO_RANGE           0x43
#define BMX160_REG_MAGN_CONFIG          0x44

/* Magnetometer Interface Registers */
#define BMX160_REG_MAGN_RANGE           0x4B
#define BMX160_REG_MAGN_IF_0            0x4C
#define BMX160_REG_MAGN_IF_1            0x4D
#define BMX160_REG_MAGN_IF_2            0x4E
#define BMX160_REG_MAGN_IF_3            0x4F

/* Interrupt Configuration */
#define BMX160_REG_INT_ENABLE_1         0x51
#define BMX160_REG_INT_OUT_CTRL         0x53
#define BMX160_REG_INT_MAP_1            0x56

/* Offset & FOC Configuration */
#define BMX160_REG_FOC_CONF             0x69
#define BMX160_REG_CONF                 0x6A
#define BMX160_REG_OFFSET_6             0x77

/* Command Register */
#define BMX160_REG_COMMAND              0x7E

/*****************************************************
 *                 BMX160 DEFAULT VALUES
 *****************************************************/
#define BMX160_CMD_ACCE_NORMAL_MODE     0x11
#define BMX160_CMD_GYRO_NORMAL_MODE     0x15
#define BMX160_CMD_MAG_NORMAL_MODE      0x19

#define BMX160_MAG_HIGH_ACCURACY_PRESET_XY  0x17
#define BMX160_MAG_HIGH_ACCURACY_PRESET_Z   0x52

#define BMX160_MAG_IF_0_DATA_MODE       0x03
#define BMX160_MAG_IF_1_DATA_MODE       0x42
#define BMX160_MAG_IF_2_DATA_MODE       0x4C
#define BMX160_MAG_IF_3_DATA_MODE       0x02

#define BMX160_REG_MAGN_IF_0_MANUAL      0x83
#define BMX160_ACCEL_OFFSET_SENSITIVITY  3.9e-3f   // mg/LSB
#define BMX160_GYRO_OFFSET_SENSITIVITY   0.061f    // deg/s per LSB

#define BMX160_REG_ACCEL_CONFIG_VALUE   0x09        // ODR 200Hz, OSR4 (BW ~20Hz, chong alias rung motor)
#define BMX160_REG_ACCEL_RANGE_VALUE    0x08        // ±8g (tranh bao hoa do rung)
#define BMX160_REG_GYRO_CONFIG_VALUE    0x2B        // ODR 800Hz
#define BMX160_REG_GYRO_RANGE_VALUE     0x00        // ±2000 dps (tranh bao hoa khi lac nhanh)
#define BMX160_REG_MAGN_CONFIG_VALUE    0x06        // ODR 25Hz
#define BMX160_REG_INT_ENABLE_1_VALUE   0x10
#define BMX160_REG_INT_OUT_CTRL_VALUE   0x08
#define BMX160_REG_INT_MAP_1_VALUE      0x80
/* 1 = chay FOC (fast offset compensation) cua BMX160 luc khoi dong.
 * FOC accel coi mat dat hien tai la nam ngang -> sai neu dat nghieng,
 * nen tam tat; offset accel duoc cap nhat tu PC (accel_offset.c). */
#define BMX160_FOC_ENABLE               0U
#define BMX160_REG_FOC_CONF_VALUE       0x7D
#define BMX160_REG_OFFSET_6_VALUE       0xC0    // gyr_off_en | acc_off_en
#define BMX160_REG_OFFSET_6_DISABLED    0x00    // tat bu offset phan cung (bo qua offset NVM)
#define BMX160_REG_MAGN_IF_0_VALUE      0x80
/* ============================================================
 * ===================== BMX160 DEFINITIONS ===================
 * ============================================================*/

#define BMX160_ADDRESS (0x68 << 1)
#define BMX160_LEN 21
#define BMX160_OFFSET 0

#define BMX160_CMD_ACCE_NORMAL_MODE 0x11
#define BMX160_CMD_GYRO_NORMAL_MODE 0x15
#define BMX160_CMD_MAG_NORMAL_MODE 0x19
#define BMX160_CMD_START_FOC 0x03
#define BMX160_REG_PMU_STATUS 0x03
#define BMX160_REG_STATUS     0x1B
#define BMX160_STATUS_FOC_RDY 0x08   // bit3: FOC hoan tat
#define BMX160_FOC_TIMEOUT_MS 500U
#define BMX160_CMD_FLUSH_FIFO 0xB0
/* ============================================================
 * ===================== BMP388 DEFINITIONS ===================
 * ============================================================*/

#define BMP388_ADDRESS (0x76 << 1)
#define BMP388_LEN 6
#define BMP388_OFFSET (BMX160_OFFSET + BMX160_LEN)
#define BMX160_REG_ERR 0x02
/* ============================================================
 * ===================== MAG CALIB ============================
 * ============================================================*/

#define MAG_OX -7.27317214f
#define MAG_OY 0.72604599f
#define MAG_OZ 35.24629018f

#define MAG_M11 1.0f
#define MAG_M12 0.0f
#define MAG_M13 0.0f

#define MAG_M21 0.0f
#define MAG_M22 1.0f
#define MAG_M23 0.0f

#define MAG_M31 0.0f
#define MAG_M32 0.0f
#define MAG_M33 1.0f

/* ============================================================
 * ===================== FUNCTION PROTOTYPES ==================
 * ============================================================*/
#define phi_alpha    0.95f
#define theta_alpha  0.95f
#define gamma_alpha  0.96f

void bmx160_init(void);
void Read_Gyro(IMU_Data_t *imu_data);
void Read_Accel(IMU_Data_t *imu_data);
void Read_Magnetic(IMU_Data_t *imu_data);
/* Blocking read + apply mag calibration immediately */
void Read_Magnetic_Blocking(IMU_Data_t *imu_data);
void Calib_Accel(IMU_Data_t *imu);
/* Phat lenh doc gyro [+ accel] [+ mag] bang DMA. Goi tu ngat TIM6 (800 Hz).
 * Bus ban -> hoan lai, tu doc khi DMA dang chay xong. Ket qua vao hang doi. */
HAL_StatusTypeDef IMU_ReadScheduled(uint8_t read_accel, uint8_t read_mag);
/* Lay 1 mau tu hang doi vao dst (gyro luon; accel neu mode >= 1; mag neu mode == 2).
 * Tra ve 1 neu co mau. Goi o main loop. */
uint8_t IMU_PopSample(IMU_Data_t *dst, uint8_t *mode);

/* Thong ke hang doi mau gyro (Live Expressions: imu_queue_stats) */
typedef struct {
    uint32_t pushed;        /* mau da doc xong, dua vao hang doi */
    uint32_t popped;        /* mau main loop da xu ly */
    uint32_t max_depth;     /* so mau cho nhieu nhat cung luc */
    uint32_t overflow;      /* hang doi day -> bo mau (main bi chan > 20 ms) */
    uint32_t deferred;      /* lenh doc bi hoan vi bus ban (van doc, khong mat) */
    uint32_t dropped;       /* lenh doc bi hoan chong len nhau -> mat 1 mau */
    uint32_t start_errors;  /* HAL tu choi bat dau DMA */
    uint32_t i2c_errors;    /* loi I2C trong luc DMA */
    uint32_t bus_recoveries;/* so lan IMU_BusRecover (DMA I2C ket) */
} IMU_QueueStats_t;
extern IMU_QueueStats_t imu_queue_stats;
void bmp388_init(void);
void Read_Barometer(Baro_Data_t *baro);
void IMU_Init(void);
HAL_StatusTypeDef IMU_Reinitialize(IMU_Data_t *imu_data);
/* ms tu luc mau gyro cuoi vao hang doi (phat hien DMA I2C ket) */
uint32_t IMU_MsSinceLastSample(void);
/* Dat lai moc (sau khi bat TIM6 / reset sensor) de watchdog khong bao nham */
void IMU_TouchSampleTimer(void);
/* Khoi phuc nhanh bus I2C3 (khong cau hinh lai cam bien). HAL_ERROR = cam bien
 * mat cau hinh (accel/gyro khong con normal) -> can RESET ALL */
HAL_StatusTypeDef IMU_BusRecover(void);
#endif /* DRIVERS_SENSOR_IMU_H_ */
