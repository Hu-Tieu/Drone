#include "imu.h"
#include "accel_offset.h"
#include "i2c.h"
#include "6_Runtime/scheduler.h"
#include "6_Runtime/timebase.h"
#include "main.h"
#include "string.h"
#include "stdbool.h"
#include "math.h"

I2C_HandleTypeDef *hi2c3_IMU      = &hi2c3;

/* Timeout I2C dang blocking (init/calib). Truoc day la HAL_MAX_DELAY: neu bus
 * bi ket (vd reset sensor dung luc DMA dang doc) MCU treo vinh vien -> mat
 * luon telemetry RF24. 20 ms >> thoi gian goi 21 byte o 400 kHz (~0.6 ms). */
#define IMU_I2C_TIMEOUT_MS 20U
/* Cho co MAG_RDY / MAG_WRDY cua BMM150 (truoc la while(1) khong gioi han) */
#define BMM150_WAIT_TIMEOUT_MS 50U

static BMX160_t g_bmx160;
static BMP388_t g_bmp388;

typedef enum {
    IMU_DMA_REQ_NONE = 0,
    IMU_DMA_REQ_GYRO,
    IMU_DMA_REQ_ACCEL,
    IMU_DMA_REQ_MAG,
    IMU_DMA_REQ_BARO
} IMU_DMA_Request_t;

static volatile IMU_DMA_Request_t g_imu_dma_req = IMU_DMA_REQ_NONE;
static IMU_Data_t *g_imu_dma_target = NULL;
static Baro_Data_t *g_baro_dma_target = NULL;
static IMU_Data_t *g_gyro_frame_target = NULL;
/* Indicates an in-progress scheduled frame read. Mode:
 * 0 = single gyro buffer (uses g_imu_dma_gyro_buf)
 * 1 = combined gyro+accel
 * 2 = combined gyro+accel+mag
 */
static uint8_t g_gyro_frame_active = 0U;
static uint8_t g_gyro_frame_mode = 0U;
/* Timebase_Cycles() luc bat dau frame gyro dang doc (= thoi diem lay mau) */
static uint32_t g_gyro_frame_cyc = 0U;
static uint8_t g_imu_dma_gyro_buf[BMX160_GYRO_LEN];
static uint8_t g_imu_dma_accel_buf[BMX160_ACCEL_LEN];
static uint8_t g_imu_dma_mag_buf[BMX160_MAG_LEN];
/* Combined frame buffer for scheduled reads (gyro [+ accel] [+ mag]) */
static uint8_t g_imu_dma_frame_buf[BMX160_TEMP_FRAME_LEN];   /* >= MAG+GYRO+ACCEL (20) */
/* Frame gyro+accel dang doc co keo dai toi thanh ghi nhiet khong */
static uint8_t g_gyro_frame_has_temp = 0U;
static uint8_t g_temp_div = 0U;
static uint8_t g_baro_dma_buf[BMP388_LEN];

/* ================= HANG DOI MAU GYRO =================
 * Lenh doc gyro duoc phat tu ngat TIM6 (IMU_ReadScheduled), khong phu thuoc
 * main loop. DMA xong -> giai ma vao g_gyro_scratch -> day vao hang doi.
 * Main loop (handle_gyro_update_pipeline) lay ra va xu ly LAN LUOT tung mau,
 * nen khi bi task khac (ToF ~2.5 ms) chan, cac mau van duoc giu lai va tinh bu,
 * khong mat du lieu. */
#define IMU_SAMPLE_QUEUE_LEN  16U   /* 16 mau = 20 ms o 800 Hz */

typedef struct {
    IMU_Data_t data;
    uint8_t    mode;   /* 0 gyro, 1 gyro+accel, 2 gyro+accel+mag */
} IMU_QueuedSample_t;

static IMU_QueuedSample_t g_sample_queue[IMU_SAMPLE_QUEUE_LEN];
static volatile uint8_t g_sample_head = 0U;   /* ghi trong ngat */
static volatile uint8_t g_sample_tail = 0U;   /* doc o main */
static IMU_Data_t g_gyro_scratch;             /* dich giai ma cua DMA gyro */

/* Den luc doc gyro ma bus dang ban (baro / frame truoc chua xong):
 * ghi nho, doc ngay khi DMA dang chay ket thuc. */
static volatile uint8_t g_gyro_read_pending = 0U;
static volatile uint8_t g_pending_accel = 0U;
static volatile uint8_t g_pending_mag = 0U;

IMU_QueueStats_t imu_queue_stats;

/* HAL_GetTick() luc mau gyro cuoi duoc dua vao hang doi (ghi trong ngat DMA).
 * Main loop dung de phat hien DMA I2C bi ket (IMU_MsSinceLastSample). */
static volatile uint32_t g_last_sample_ms = 0U;

static void imu_service_pending_read(void);

/* Gianh bus I2C3 cho 1 giao dich DMA. Nguyen tu (khoa ngat vai chu ky): TIM6
 * (doc gyro, prio 1) co the bi ngat I2C/DMA (prio 0) chen ngang, main loop
 * (doc baro) co the bi TIM6 chen ngang. Lenh HAL dai (~100 us cho pha dia chi,
 * cho co bang HAL_GetTick) goi SAU khi da mo ngat lai. */
static uint8_t imu_claim_bus(IMU_DMA_Request_t req, uint8_t respect_pending)
{
    uint32_t primask = __get_PRIMASK();
    uint8_t ok = 0U;

    __disable_irq();
    if ((g_imu_dma_req == IMU_DMA_REQ_NONE) &&
        ((respect_pending == 0U) || (g_gyro_read_pending == 0U)) &&
        (HAL_I2C_GetState(hi2c3_IMU) == HAL_I2C_STATE_READY) &&
        (__HAL_I2C_GET_FLAG(hi2c3_IMU, I2C_FLAG_BUSY) == RESET))
    {
        g_imu_dma_req = req;
        ok = 1U;
    }
    __set_PRIMASK(primask);
    return ok;
}

static HAL_StatusTypeDef imu_start_read_dma(IMU_DMA_Request_t req,
                                            uint8_t reg,
                                            uint8_t *buf,
                                            uint16_t len,
                                            IMU_Data_t *target)
{
    HAL_StatusTypeDef st;

    if ((target == NULL) || (imu_claim_bus(req, 0U) == 0U))
    {
        return HAL_BUSY;
    }

    g_imu_dma_target = target;

    st = HAL_I2C_Mem_Read_DMA(hi2c3_IMU,
                              BMX160_ADDRESS,
                              reg,
                              I2C_MEMADD_SIZE_8BIT,
                              buf,
                              len);
    if (st != HAL_OK)
    {
        g_imu_dma_target = NULL;
        g_imu_dma_req = IMU_DMA_REQ_NONE;
    }

    return st;
}

static HAL_StatusTypeDef baro_start_read_dma(Baro_Data_t *target)
{
    HAL_StatusTypeDef st;

    /* Nhuong gyro: dang co lenh doc gyro bi hoan thi khong chiem bus */
    if ((target == NULL) || (imu_claim_bus(IMU_DMA_REQ_BARO, 1U) == 0U))
    {
        return HAL_BUSY;
    }

    g_baro_dma_target = target;

    st = HAL_I2C_Mem_Read_DMA(hi2c3_IMU,
                              BMP388_ADDRESS,
                              BMP388_REG_DATA,
                              I2C_MEMADD_SIZE_8BIT,
                              g_baro_dma_buf,
                              BMP388_LEN);
    if (st != HAL_OK)
    {
        g_baro_dma_target = NULL;
        g_imu_dma_req = IMU_DMA_REQ_NONE;
    }

    return st;
}

static void I2C_BusRecovery(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    // 1. Enable clock GPIO nếu chưa
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    // 2. Config SCL (PA8) và SDA (PC9) thành Open-Drain Output
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull  = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;

    // SCL
    GPIO_InitStruct.Pin = IMU_CLK_Pin;
    HAL_GPIO_Init(IMU_CLK_GPIO_Port, &GPIO_InitStruct);

    // SDA
    GPIO_InitStruct.Pin = IMU_SDA_Pin;
    HAL_GPIO_Init(IMU_SDA_GPIO_Port, &GPIO_InitStruct);

    // 3. Đảm bảo SDA đang HIGH
    HAL_GPIO_WritePin(IMU_SDA_GPIO_Port, IMU_SDA_Pin, GPIO_PIN_SET);
    HAL_Delay(1);

    // 4. Toggle SCL 9 lần để giải phóng slave
    for (int i = 0; i < 9; i++)
    {
        HAL_GPIO_WritePin(IMU_CLK_GPIO_Port, IMU_CLK_Pin, GPIO_PIN_RESET);
        HAL_Delay(1);

        HAL_GPIO_WritePin(IMU_CLK_GPIO_Port, IMU_CLK_Pin, GPIO_PIN_SET);
        HAL_Delay(1);
    }

    // 5. Tạo STOP condition thủ công
    HAL_GPIO_WritePin(IMU_SDA_GPIO_Port, IMU_SDA_Pin, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(IMU_CLK_GPIO_Port, IMU_CLK_Pin, GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(IMU_SDA_GPIO_Port, IMU_SDA_Pin, GPIO_PIN_SET);
    HAL_Delay(1);
}

static HAL_StatusTypeDef bmx160_write(uint8_t reg, uint8_t data)
{
    return HAL_I2C_Mem_Write(hi2c3_IMU,
                             BMX160_ADDRESS,
                             reg,
                             I2C_MEMADD_SIZE_8BIT,
                             &data,
                             1,
                             IMU_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef bmx160_read(uint8_t reg, uint8_t *data)
{
    return HAL_I2C_Mem_Read(hi2c3_IMU,
                            BMX160_ADDRESS,
                            reg,
                            I2C_MEMADD_SIZE_8BIT,
                            data,
                            1,
                            IMU_I2C_TIMEOUT_MS);
}

static uint8_t bmx160_check_id(void)
{
    uint8_t id = 0;
    bmx160_read(BMX160_REG_CHIP_ID, &id);
    return id;   // phải = 0xD8
}

static uint8_t bmx160_read_pmu(void)
{
    uint8_t status = 0;
    bmx160_read(BMX160_REG_PMU_STATUS, &status);
    return status;
}

static void bmx160_soft_reset(void)
{
    bmx160_write(BMX160_REG_COMMAND, 0xB6);
    HAL_Delay(20);   // >= 10ms
}

static void bmx160_set_accel_normal(void)
{
    bmx160_write(BMX160_REG_COMMAND, BMX160_CMD_ACCE_NORMAL_MODE);
    HAL_Delay(5);
}

static void bmx160_set_gyro_normal(void)
{
    bmx160_write(BMX160_REG_COMMAND, BMX160_CMD_GYRO_NORMAL_MODE);
    HAL_Delay(80);
}

static void bmx160_set_mag_normal(void)
{
    bmx160_write(BMX160_REG_COMMAND, BMX160_CMD_MAG_NORMAL_MODE);
    HAL_Delay(50);
}

static void bmm150_read(uint8_t reg, uint8_t *buf, uint8_t len) {
    HAL_I2C_Mem_Write(hi2c3_IMU, BMX160_ADDRESS,
    BMX160_REG_MAGN_IF_1,
    I2C_MEMADD_SIZE_8BIT, &reg, 1, IMU_I2C_TIMEOUT_MS);

    /* Truoc la while(1): bus/cam bien hong -> treo MCU vinh vien luc reset */
    const uint32_t wait_start = HAL_GetTick();
    while ((HAL_GetTick() - wait_start) < BMM150_WAIT_TIMEOUT_MS)
    {
        uint8_t status = bmx160_read_pmu();
        if ((status & 0x04) == 0x04) { // bit 1: MAG_RDY
            break;
        }
    }
    HAL_Delay(1);
    HAL_I2C_Mem_Read(hi2c3_IMU, BMX160_ADDRESS,
    BMX160_REG_MAG_DATA_0,
    I2C_MEMADD_SIZE_8BIT, buf, len, IMU_I2C_TIMEOUT_MS);
}

static void bmm150_write(uint8_t reg, uint8_t data) {
    HAL_I2C_Mem_Write(hi2c3_IMU, BMX160_ADDRESS, BMX160_REG_MAGN_IF_3,
            I2C_MEMADD_SIZE_8BIT, &data, 1, IMU_I2C_TIMEOUT_MS);    

    HAL_I2C_Mem_Write(hi2c3_IMU, BMX160_ADDRESS, BMX160_REG_MAGN_IF_2,
            I2C_MEMADD_SIZE_8BIT, &reg, 1, IMU_I2C_TIMEOUT_MS);

    const uint32_t wait_start = HAL_GetTick();
    while ((HAL_GetTick() - wait_start) < BMM150_WAIT_TIMEOUT_MS)
    {
        uint8_t status = bmx160_read_pmu();
        if ((status & 0x04) == 0x04) { // bit 1: MAG_WRDY
            break;
        }
    }
}

static void bmm150_read_trim(BMX160_t *t) {
    uint8_t buf[2];

    // dig_x1, dig_y1
    bmm150_read(0x5D, buf, 2);
    t->trim.dig_x1 = (int8_t) buf[0];
    t->trim.dig_y1 = (int8_t) buf[1];
    // dig_z4
    bmm150_read(0x62, buf, 2);
    t->trim.dig_z4 = (int16_t) ((buf[1] << 8) | buf[0]);

    // dig_x2, dig_y2
    bmm150_read(0x64, buf, 2);
    t->trim.dig_x2 = (int8_t) buf[0];
    t->trim.dig_y2 = (int8_t) buf[1];

    // dig_z2
    bmm150_read(0x68, buf, 2);
    t->trim.dig_z2 = (int16_t) ((buf[1] << 8) | buf[0]);

    // dig_z1
    bmm150_read(0x6A, buf, 2);
    t->trim.dig_z1 = (uint16_t) ((buf[1] << 8) | buf[0]);

    // dig_xyz1
    bmm150_read(0x6C, buf, 2);
    t->trim.dig_xyz1 = (uint16_t) ((buf[1] << 8) | buf[0]);

    // dig_z3
    bmm150_read(0x6E, buf, 2);
    t->trim.dig_z3 = (int16_t) ((buf[1] << 8) | buf[0]);

    // dig_xy2, dig_xy1
    bmm150_read(0x70, buf, 2);
    t->trim.dig_xy2 = (int8_t) buf[0];
    t->trim.dig_xy1 = buf[1];
}

void bmp388_init(void) {
    uint8_t cmd;

    /* Bosch: cau hinh OSR / ODR / IIR khi dang SLEEP, bat normal mode sau cung
     * (truoc day bat normal truoc roi moi doi cau hinh). */
    cmd = 0x00U;   /* sleep */
    HAL_I2C_Mem_Write(hi2c3_IMU, BMP388_ADDRESS, BMP388_REG_PWR_CTRL,
            I2C_MEMADD_SIZE_8BIT, &cmd, 1, IMU_I2C_TIMEOUT_MS);
    HAL_Delay(2);

    // 2. Set oversampling
    cmd = BMP388_REG_OSR_VALUE;
    HAL_I2C_Mem_Write(hi2c3_IMU, BMP388_ADDRESS, BMP388_REG_OSR,
            I2C_MEMADD_SIZE_8BIT, &cmd, 1, IMU_I2C_TIMEOUT_MS);
    HAL_Delay(2);

    // 3. Set ODR
    cmd = BMP388_REG_ODR_VALUE;
    HAL_I2C_Mem_Write(hi2c3_IMU, BMP388_ADDRESS, BMP388_REG_ODR,
            I2C_MEMADD_SIZE_8BIT, &cmd, 1, IMU_I2C_TIMEOUT_MS);
    HAL_Delay(2);

    // 4. Set config
    cmd = BMP388_REG_CONFIG_VALUE;
    HAL_I2C_Mem_Write(hi2c3_IMU, BMP388_ADDRESS, BMP388_REG_CONFIG,
            I2C_MEMADD_SIZE_8BIT, &cmd, 1, IMU_I2C_TIMEOUT_MS);
    HAL_Delay(2);

    // 1. Power control: bat ap suat + nhiet, normal mode (sau khi da cau hinh)
    cmd = BMP388_REG_PWR_CTRL_VALUE;
    HAL_I2C_Mem_Write(hi2c3_IMU, BMP388_ADDRESS, BMP388_REG_PWR_CTRL,
            I2C_MEMADD_SIZE_8BIT, &cmd, 1, IMU_I2C_TIMEOUT_MS);
    HAL_Delay(2);

    uint8_t data[30] = {0};
    // 5. Read calibration data (21 bytes). Loi I2C -> thu lai; van loi thi calib = 0
    //    -> ap suat ra ngoai 30..120 kPa, estimator do cao tu bo baro (khong bao gia tri rac).
    HAL_StatusTypeDef cal_st = HAL_ERROR;
    for (uint8_t attempt = 0U; (attempt < 3U) && (cal_st != HAL_OK); attempt++)
    {
        cal_st = HAL_I2C_Mem_Read(hi2c3_IMU, BMP388_ADDRESS, BMP388_REG_CALIB_DATA,
                I2C_MEMADD_SIZE_8BIT, &data[0], 21, IMU_I2C_TIMEOUT_MS);
        if (cal_st != HAL_OK)
            HAL_Delay(2);
    }
    if (cal_st != HAL_OK)
    {
        memset(data, 0, sizeof(data));
    }

    uint16_t NVM_PAR_T1 = ((uint16_t) data[1] << 8) | data[0];
    uint16_t NVM_PAR_T2 = ((uint16_t) data[3] << 8) | data[2];
    int8_t NVM_PAR_T3 = data[4];

    int16_t NVM_PAR_P1 = ((int16_t) data[6] << 8) | data[5];
    int16_t NVM_PAR_P2 = ((int16_t) data[8] << 8) | data[7];
    int8_t NVM_PAR_P3 = data[9];
    int8_t NVM_PAR_P4 = data[10];
    uint16_t NVM_PAR_P5 = ((uint16_t) data[12] << 8) | data[11];
    uint16_t NVM_PAR_P6 = ((uint16_t) data[14] << 8) | data[13];
    int8_t NVM_PAR_P7 = data[15];
    int8_t NVM_PAR_P8 = data[16];
    int16_t NVM_PAR_P9 = ((int16_t) data[18] << 8) | data[17];
    int8_t NVM_PAR_P10 = data[19];
    int8_t NVM_PAR_P11 = data[20];

    // 6. Compute actual calibration parameters (the formulas từ datasheet)
    g_bmp388.calib.par_t1 = NVM_PAR_T1 * 256.0f;          // 2^-8
    g_bmp388.calib.par_t2 = NVM_PAR_T2 / (float) (1UL << 30);
    g_bmp388.calib.par_t3 = NVM_PAR_T3 / (float) (1ULL << 48);

    g_bmp388.calib.par_p1 = (NVM_PAR_P1 - (1 << 14)) / (float) (1 << 20);
    g_bmp388.calib.par_p2 = (NVM_PAR_P2 - (1 << 14)) / (float) (1 << 29);
    g_bmp388.calib.par_p3 = NVM_PAR_P3 / (float) (1ULL << 32);        // 2^32
    g_bmp388.calib.par_p4 = NVM_PAR_P4 / (float) (1ULL << 37);
    g_bmp388.calib.par_p5 = NVM_PAR_P5 * 8.0f;            // 2^-3
    g_bmp388.calib.par_p6 = NVM_PAR_P6 / 64.0f;           // 2^6
    g_bmp388.calib.par_p7 = NVM_PAR_P7 / 256.0f;          // 2^8
    g_bmp388.calib.par_p8 = NVM_PAR_P8 / 32768.0f;        // 2^15
    g_bmp388.calib.par_p9 = NVM_PAR_P9 / (float) (1ULL << 48);
    g_bmp388.calib.par_p10 = NVM_PAR_P10 / (float) (1ULL << 48);
    g_bmp388.calib.par_p11 = NVM_PAR_P11 / 36893488147419103232.0f; // 2^65
}

static void imu_apply_baro(Baro_Data_t *baro, const uint8_t *data)
{
    uint32_t p_raw = (data[0]) | (data[1] << 8) | (data[2] << 16);
    int32_t t_raw = (int32_t)((data[3]) | (data[4] << 8) | (data[5] << 16));
    static uint32_t s_last_p_raw = 0xFFFFFFFFU;
    static int32_t  s_last_t_raw = -1;

    /* Doc 50 Hz dung bang ODR 50 Hz -> ~5% lan doc gap lai mau cu: khong tinh lai,
     * khong tang seq de LPF / estimator khong coi la mau moi. */
    if ((p_raw == s_last_p_raw) && (t_raw == s_last_t_raw))
    {
        return;
    }
    s_last_p_raw = p_raw;
    s_last_t_raw = t_raw;

    float t_adc = (float)t_raw;
    float p_adc = (float)p_raw;

    const BMP388_Calib *c = &g_bmp388.calib;

    // ===== TEMPERATURE =====
    float dt = t_adc - c->par_t1;
    float dt2 = dt * dt;

    float temperature = dt * c->par_t2 + dt2 * c->par_t3;

    // ===== PRECOMPUTE =====
    float t  = temperature;
    float t2 = t * t;
    float t3 = t2 * t;

    float p  = p_adc;
    float p2 = p * p;
    float p3 = p2 * p;

    // ===== PRESSURE =====
    float out1 =
        c->par_p5 +
        c->par_p6 * t +
        c->par_p7 * t2 +
        c->par_p8 * t3;

    float out2 =
        p * (c->par_p1 +
             c->par_p2 * t +
             c->par_p3 * t2 +
             c->par_p4 * t3);

    float out3 =
        p2 * (c->par_p9 + c->par_p10 * t);

    float pressure =
        out1 + out2 + out3 + c->par_p11 * p3;

    baro->temperature = temperature;
    baro->pressure = pressure;
    baro->seq++;
}

void Read_Barometer(Baro_Data_t *baro)
{
    (void)baro_start_read_dma(baro);
}

void bmx160_init(void) {
        /* 1. Reset */
    HAL_I2C_DeInit(hi2c3_IMU);
    I2C_BusRecovery();
    HAL_I2C_Init(hi2c3_IMU);
    HAL_Delay(10);
	memset(&g_bmx160.trim, 0, sizeof(g_bmx160.trim));
    bmx160_soft_reset();
    bmx160_write(BMX160_REG_COMMAND, BMX160_CMD_FLUSH_FIFO);
    /* 2. Check ID */
    if (bmx160_check_id() != 0xD8)
    {
        // handle error
        return;
    }
    bmx160_write(BMX160_REG_COMMAND, 0x10);
    HAL_Delay(2);
    bmx160_write(BMX160_REG_COMMAND, 0x14);
    HAL_Delay(2);
    bmx160_write(BMX160_REG_COMMAND, 0x18);
    HAL_Delay(2);

    bmx160_set_accel_normal();
    bmx160_set_gyro_normal();
    bmx160_set_mag_normal();

    /* 4. Config accel */
    bmx160_write(BMX160_REG_ACCEL_CONFIG, BMX160_REG_ACCEL_CONFIG_VALUE);
    bmx160_write(BMX160_REG_ACCEL_RANGE,  BMX160_REG_ACCEL_RANGE_VALUE);

    /* 5. Config gyro */
    bmx160_write(BMX160_REG_GYRO_CONFIG,  BMX160_REG_GYRO_CONFIG_VALUE);
    bmx160_write(BMX160_REG_GYRO_RANGE,   BMX160_REG_GYRO_RANGE_VALUE);

#if BMX160_FOC_ENABLE
    bmx160_write(BMX160_REG_FOC_CONF, BMX160_REG_FOC_CONF_VALUE);
    bmx160_write(BMX160_REG_OFFSET_6, BMX160_REG_OFFSET_6_VALUE);
#else
    bmx160_write(BMX160_REG_OFFSET_6, BMX160_REG_OFFSET_6_DISABLED);
#endif
    /* 6. Config mag */
    bmx160_write(BMX160_REG_COMMAND, BMX160_CMD_MAG_NORMAL_MODE);
    HAL_Delay(1);
    bmx160_write(BMX160_REG_MAGN_IF_0, 0x83);
    HAL_Delay(1);

    /* BMM150 o suspend chi doc / ghi duoc 0x4B: bat nguon TRUOC khi doc trim
     * (truoc day doc trim truoc khi bat nguon). Start-up suspend -> sleep ~3 ms. */
    bmm150_write(0x4B, 0x01);   // Power on
    HAL_Delay(3);
    bmm150_read_trim(&g_bmx160);
    bmm150_write(0x4C, 0x00);   // Normal mode
    bmm150_write(0x51, 0x04); // enable mag data readout
    bmm150_write(0x52, 0x0E); // enable mag data readout

    bmx160_write(BMX160_REG_MAGN_IF_3, BMX160_MAG_IF_3_DATA_MODE);
    bmx160_write(BMX160_REG_MAGN_IF_2, BMX160_MAG_IF_2_DATA_MODE);
    bmx160_write(BMX160_REG_MAGN_IF_1, BMX160_MAG_IF_1_DATA_MODE);
    bmx160_write(BMX160_REG_MAGN_CONFIG, BMX160_REG_MAGN_CONFIG_VALUE);
    bmx160_write(BMX160_REG_MAGN_IF_0, BMX160_MAG_IF_0_DATA_MODE);
#if BMX160_FOC_ENABLE
    bmx160_write(BMX160_REG_COMMAND, BMX160_CMD_START_FOC);
    HAL_Delay(2);

    /* Cho FOC xong (~250ms) truoc khi tinh bias phan mem,
     * neu khong offset thanh ghi thay doi sau khi da do bias. */
    uint32_t foc_start = HAL_GetTick();
    uint8_t status = 0;
    do {
        HAL_Delay(5);
        bmx160_read(BMX160_REG_STATUS, &status);
    } while (((status & BMX160_STATUS_FOC_RDY) == 0U) &&
             ((HAL_GetTick() - foc_start) < BMX160_FOC_TIMEOUT_MS));
#endif

}

static void imu_apply_gyro(IMU_Data_t *imu, const uint8_t *data)
{
    int16_t gx = (int16_t)(data[0] | (data[1] << 8));
    int16_t gy = (int16_t)(data[2] | (data[3] << 8));
    int16_t gz = (int16_t)(data[4] | (data[5] << 8));

    imu->gy = gx * 0.06103515625f * M_PI / 180.0f;
    imu->gx = gy * 0.06103515625f * M_PI / 180.0f;
    imu->gz = -gz * 0.06103515625f * M_PI / 180.0f;
}

static void imu_apply_accel(IMU_Data_t *imu_data, const uint8_t *data)
{
    int16_t ax = (int16_t)(data[0] | (data[1] << 8));
    int16_t ay = (int16_t)(data[2] | (data[3] << 8));
    int16_t az = (int16_t)(data[4] | (data[5] << 8));

    /* Cong offset tu PC (accel_offset.c) ngay sau khi doi don vi, de moi
     * noi dung sensor.imu.a* deu thay gia tri da calib. */
    imu_data->ay = -ax * 0.000244140625f * 9.807f + AccelOffset_Get(ACCEL_OFFSET_AXIS_Y);
    imu_data->ax = -ay * 0.000244140625f * 9.807f + AccelOffset_Get(ACCEL_OFFSET_AXIS_X);
    imu_data->az = az * 0.000244140625f * 9.807f + AccelOffset_Get(ACCEL_OFFSET_AXIS_Z);
}

static void imu_apply_magnetic(IMU_Data_t *imu_data, const uint8_t *data)
{
    int16_t raw_x, raw_y, raw_z;
    uint16_t raw_rhall;

    /* X axis */
    uint8_t lsb_x = (data[0] & 0xF8) >> 3;   // chỉ lấy bit 7:3
    int8_t msb_x = (int8_t) data[1];          // full 8 bit có dấu
    raw_x = ((int16_t) (msb_x * 32)) | lsb_x; // <<5

    /* Y axis */
    uint8_t lsb_y = (data[2] & 0xF8) >> 3;
    int8_t msb_y = (int8_t) data[3];
    raw_y = ((int16_t) (msb_y * 32)) | lsb_y;

    /* Z axis */
    uint8_t lsb_z = (data[4] & 0xFE) >> 1;
    int8_t msb_z = (int8_t) data[5];
    raw_z = ((int16_t) (msb_z <<7)) | lsb_z;
    /* RHALL */
    uint8_t lsb_r = (data[6] & 0xFC) >> 2;
    uint8_t msb_r = data[7];
    raw_rhall = ((uint16_t) msb_r << 6) | lsb_r;

    float comp_x = 0.0f;
    float comp_y = 0.0f;
    float comp_z = 0.0f;

    /* ===================== X ===================== */
    if (raw_x != BMM150_XYAXES_FLIP_OVERFLOW_ADCVAL)
    {
        float r = (raw_rhall != 0) ?
                  (float)raw_rhall :
                  (float)g_bmx160.trim.dig_xyz1;

        if (r != 0.0f)
        {
            float tmp = ((float)g_bmx160.trim.dig_xyz1 * 16384.0f / r) - 16384.0f;

            float val =
                (((float)g_bmx160.trim.dig_xy2 * tmp * tmp / 128.0f) +
                 (tmp * (float)g_bmx160.trim.dig_xy1 * 128.0f)) / 512.0f
                + 1048576.0f;

            val = val * ((float)g_bmx160.trim.dig_x2 + 160.0f) / 4096.0f;

            comp_x = ((float)raw_x * val / 8192.0f
                      + (float)g_bmx160.trim.dig_x1 * 8.0f) / 16.0f;
        }
    }

    /* ===================== Y ===================== */
    if (raw_y != BMM150_XYAXES_FLIP_OVERFLOW_ADCVAL)
    {
        float r = (raw_rhall != 0) ?
                  (float)raw_rhall :
                  (float)g_bmx160.trim.dig_xyz1;

        if (r != 0.0f)
        {
            float tmp = ((float)g_bmx160.trim.dig_xyz1 * 16384.0f / r) - 16384.0f;

            float val =
                (((float)g_bmx160.trim.dig_xy2 * tmp * tmp / 128.0f) +
                 (tmp * (float)g_bmx160.trim.dig_xy1 * 128.0f)) / 512.0f
                + 1048576.0f;

            val = val * ((float)g_bmx160.trim.dig_y2 + 160.0f) / 4096.0f;

            comp_y = ((float)raw_y * val / 8192.0f
                      + (float)g_bmx160.trim.dig_y1 * 8.0f) / 16.0f;
        }
    }

    /* ===================== Z ===================== */
    if (raw_z != BMM150_ZAXIS_HALL_OVERFLOW_ADCVAL)
    {
        if (g_bmx160.trim.dig_z1 != 0 &&
            g_bmx160.trim.dig_z2 != 0 &&
            g_bmx160.trim.dig_xyz1 != 0 &&
            raw_rhall != 0)
        {
            float tmp = (float)raw_rhall - (float)g_bmx160.trim.dig_xyz1;

            float val = ((float)g_bmx160.trim.dig_z3 * tmp) / 4.0f;

            float z = ((float)raw_z - (float)g_bmx160.trim.dig_z4) * 32768.0f;

            float tmp2 =
                ((float)g_bmx160.trim.dig_z1 *
                 (float)raw_rhall * 2.0f + 32768.0f) / 65536.0f;

            comp_z = (z - val) /
                     ((float)g_bmx160.trim.dig_z2 + tmp2);

            /* Bosch: bao hoa TRUOC khi chia 16 (truoc day chia truoc -> khong bao gio cat) */
            if (comp_z > BMM150_POSITIVE_SATURATION_Z)
                comp_z = BMM150_POSITIVE_SATURATION_Z;

            if (comp_z < BMM150_NEGATIVE_SATURATION_Z)
                comp_z = BMM150_NEGATIVE_SATURATION_Z;

            comp_z /= 16.0f;
        }
    }

    /* ===================== Axis swap ===================== */
    float mx = comp_x + MAG_OX;
    float my = comp_y + MAG_OY;
    float mz = comp_z + MAG_OZ;

    /* SOFT IRON (matrix 3x3) */
    float mx_cal = MAG_M11*mx + MAG_M12*my + MAG_M13*mz;
    float my_cal = MAG_M21*mx + MAG_M22*my + MAG_M23*mz;
    float mz_cal = MAG_M31*mx + MAG_M32*my + MAG_M33*mz;

    /* lưu lại */
    imu_data->mx = my_cal;
    imu_data->my = mx_cal;
    imu_data->mz = -mz_cal;

}

void IMU_Init(void) {
    Timebase_Init();   /* truoc mau dau tien: t_cyc cua moi mau dung DWT CYCCNT */
    bmx160_init();
    bmp388_init();
    g_last_sample_ms = HAL_GetTick();
}

uint32_t IMU_MsSinceLastSample(void)
{
    return HAL_GetTick() - g_last_sample_ms;
}

void IMU_TouchSampleTimer(void)
{
    g_last_sample_ms = HAL_GetTick();
}

/* Khoi phuc nhanh khi DMA I2C3 ket (SCL/SDA bi cam bien giu sau va dap, sut ap):
 * I2C F4 khong co timeout phan cung -> khong co callback xong / loi nao, co
 * g_imu_dma_req ket mai, TIM6 chi hoan lenh doc -> khong mau gyro -> rate loop,
 * ESC, telemetry deu dung (PWM giu gia tri cuoi). Goi tu main loop.
 * Khong cau hinh lai cam bien (lau, can dung yen). HAL_OK = bus song lai va
 * accel + gyro van o che do normal; HAL_ERROR = cam bien da mat cau hinh (vd
 * reset do sut ap) -> can RESET ALL. Chan ~25 ms (9 xung SCL dung HAL_Delay). */
HAL_StatusTypeDef IMU_BusRecover(void)
{
    uint8_t pmu = 0U;
    HAL_StatusTypeDef st;

    HAL_NVIC_DisableIRQ(TIM6_DAC_IRQn);   /* TIM6 khong phat lenh doc giua chung */

    if ((hi2c3_IMU->hdmarx != NULL) &&
        (HAL_DMA_GetState(hi2c3_IMU->hdmarx) != HAL_DMA_STATE_READY))
    {
        (void)HAL_DMA_Abort(hi2c3_IMU->hdmarx);
    }
    (void)HAL_I2C_DeInit(hi2c3_IMU);
    I2C_BusRecovery();
    (void)HAL_I2C_Init(hi2c3_IMU);

    __disable_irq();
    g_imu_dma_req = IMU_DMA_REQ_NONE;
    g_imu_dma_target = NULL;
    g_baro_dma_target = NULL;
    g_gyro_frame_target = NULL;
    g_gyro_frame_active = 0U;
    g_gyro_frame_mode = 0U;
    g_gyro_read_pending = 0U;
    g_pending_accel = 0U;
    g_pending_mag = 0U;
    __enable_irq();
    imu_queue_stats.bus_recoveries++;

    /* PMU_STATUS: acc [5:4], gyr [3:2]; 01 = normal */
    st = bmx160_read(BMX160_REG_PMU_STATUS, &pmu);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);

    if ((st != HAL_OK) || (((pmu >> 4) & 0x03U) != 0x01U) || (((pmu >> 2) & 0x03U) != 0x01U))
        return HAL_ERROR;
    return HAL_OK;
}

HAL_StatusTypeDef IMU_Reinitialize(IMU_Data_t *imu_data)
{
    uint8_t device_id = 0U;
    HAL_StatusTypeDef status;

    if (imu_data == NULL)
        return HAL_ERROR;

    /* Luon huy DMA + DeInit I2C (khong return som): neu return o day thi I2C
     * con ket BUSY, khong DMA gyro nao chay lai -> khong co NRF24_Send.
     * IMU_Init() ben duoi se bus-recovery + HAL_I2C_Init lai tu dau. */
    if ((hi2c3_IMU->hdmarx != NULL) &&
        (HAL_DMA_GetState(hi2c3_IMU->hdmarx) != HAL_DMA_STATE_READY))
    {
        (void)HAL_DMA_Abort(hi2c3_IMU->hdmarx);
    }
    (void)HAL_I2C_DeInit(hi2c3_IMU);

    g_imu_dma_req = IMU_DMA_REQ_NONE;
    g_imu_dma_target = NULL;
    g_baro_dma_target = NULL;
    g_gyro_frame_target = NULL;
    g_gyro_frame_active = 0U;
    g_gyro_frame_mode = 0U;
    memset(g_imu_dma_gyro_buf, 0, sizeof(g_imu_dma_gyro_buf));
    memset(g_imu_dma_accel_buf, 0, sizeof(g_imu_dma_accel_buf));
    memset(g_imu_dma_mag_buf, 0, sizeof(g_imu_dma_mag_buf));
    memset(g_imu_dma_frame_buf, 0, sizeof(g_imu_dma_frame_buf));
    memset(g_baro_dma_buf, 0, sizeof(g_baro_dma_buf));
    g_sample_head = 0U;
    g_sample_tail = 0U;
    g_last_sample_ms = HAL_GetTick();
    g_gyro_read_pending = 0U;
    g_pending_accel = 0U;
    g_pending_mag = 0U;
    memset(&g_gyro_scratch, 0, sizeof(g_gyro_scratch));
    memset(&g_bmx160, 0, sizeof(g_bmx160));
    memset(&g_bmp388, 0, sizeof(g_bmp388));
    memset(imu_data, 0, sizeof(*imu_data));

    IMU_Init();

    status = HAL_I2C_Mem_Read(hi2c3_IMU,
                              BMX160_ADDRESS,
                              BMX160_REG_CHIP_ID,
                              I2C_MEMADD_SIZE_8BIT,
                              &device_id,
                              1U,
                              100U);
    if (status != HAL_OK)
        return status;
    if (device_id != 0xD8U)
        return HAL_ERROR;

    status = HAL_I2C_Mem_Read(hi2c3_IMU,
                              BMP388_ADDRESS,
                              BMP388_REG_CHIP_ID,
                              I2C_MEMADD_SIZE_8BIT,
                              &device_id,
                              1U,
                              100U);
    if (status != HAL_OK)
        return status;
    if (device_id != 0x50U)
        return HAL_ERROR;

    Calib_Accel(imu_data);
    return HAL_OK;
}

void Calib_Accel(IMU_Data_t *imu)
{
    uint8_t buf[BMX160_ACCEL_LEN];
    const int N = ACCEL_CALIB_SAMPLES;
    float sum = 0.0f;
    int ok_count = 0;
    IMU_Data_t tmp = {0};

    for (int i = 0; i < N; ++i) {
        /* read full accel packet (6 bytes); bo qua mau loi thay vi cong rac */
        if (HAL_I2C_Mem_Read(hi2c3_IMU,BMX160_ADDRESS,BMX160_REG_ACCEL_DATA_0,
                             I2C_MEMADD_SIZE_8BIT,buf,BMX160_ACCEL_LEN,IMU_I2C_TIMEOUT_MS) == HAL_OK)
        {
            imu_apply_accel(&tmp, buf);
            sum += sqrtf(tmp.ax * tmp.ax + tmp.ay * tmp.ay + tmp.az * tmp.az);
            ok_count++;
        }

        HAL_Delay(6); // small pause between samples (ODR 200Hz -> ~5ms; shorter delay acceptable)
    }

    imu->g_est = (ok_count > 0) ? (sum / (float)ok_count) : 0.0f;  /* 0 -> dung GRAVITY */
    /* store last accel/raw values in imu structure as well */
    imu->ax = tmp.ax;
    imu->ay = tmp.ay;
    imu->az = tmp.az;
}
void Read_Gyro(IMU_Data_t *imu)
{
    (void)imu_start_read_dma(IMU_DMA_REQ_GYRO,
                             BMX160_REG_GYRO_DATA_0,
                             g_imu_dma_gyro_buf,
                             BMX160_GYRO_LEN,
                             imu);
}

void Read_Accel(IMU_Data_t *imu_data)
{
    (void)imu_start_read_dma(IMU_DMA_REQ_ACCEL,
                             BMX160_REG_ACCEL_DATA_0,
                             g_imu_dma_accel_buf,
                             BMX160_ACCEL_LEN,
                             imu_data);
}

void Read_Magnetic(IMU_Data_t *imu_data)
{
    (void)imu_start_read_dma(IMU_DMA_REQ_MAG,
                             BMX160_REG_MAG_DATA_0,
                             g_imu_dma_mag_buf,
                             BMX160_MAG_LEN,
                             imu_data);
}

void Read_Magnetic_Blocking(IMU_Data_t *imu_data)
{
    uint8_t buf[BMX160_MAG_LEN];

    HAL_I2C_Mem_Read(hi2c3_IMU,
                     BMX160_ADDRESS,
                     BMX160_REG_MAG_DATA_0,
                     I2C_MEMADD_SIZE_8BIT,
                     buf,
                     BMX160_MAG_LEN,
                     IMU_I2C_TIMEOUT_MS);

    imu_apply_magnetic(imu_data, buf);
}

/* Bat dau 1 frame gyro [+ accel] [+ mag] vao g_gyro_scratch.
 * Gianh bus TRUOC roi moi ghi bien frame (tranh de len frame dang chay). */
static HAL_StatusTypeDef imu_start_gyro_frame(uint8_t read_accel, uint8_t read_mag)
{
    HAL_StatusTypeDef st;
    uint8_t reg;
    uint8_t *buf;
    uint16_t len;
    uint8_t frame_mode;

    if ((read_accel != 0U) && (read_mag != 0U))
    {
        /* gyro + accel + mag (doc tu MAG_DATA_0) */
        frame_mode = 2U;
        reg = BMX160_REG_MAG_DATA_0;
        buf = g_imu_dma_frame_buf;
        len = BMX160_MAG_LEN + BMX160_GYRO_LEN + BMX160_ACCEL_LEN;
    }
    else if (read_accel != 0U)
    {
        /* gyro + accel (thinh thoang keo dai toi thanh ghi nhiet) */
        frame_mode = 1U;
        reg = BMX160_REG_GYRO_DATA_0;
        buf = g_imu_dma_frame_buf;
        len = BMX160_GYRO_LEN + BMX160_ACCEL_LEN;
        if (g_temp_div >= BMX160_TEMP_EVERY_N_ACCEL)
        {
            len = BMX160_TEMP_FRAME_LEN;
        }
    }
    else
    {
        /* chi gyro */
        frame_mode = 0U;
        reg = BMX160_REG_GYRO_DATA_0;
        buf = g_imu_dma_gyro_buf;
        len = BMX160_GYRO_LEN;
    }

    if (imu_claim_bus(IMU_DMA_REQ_GYRO, 0U) == 0U)
    {
        return HAL_BUSY;
    }

    if (frame_mode == 1U)
    {
        if (len == BMX160_TEMP_FRAME_LEN)
        {
            g_gyro_frame_has_temp = 1U;
            g_temp_div = 0U;
        }
        else
        {
            g_gyro_frame_has_temp = 0U;
            g_temp_div++;
        }
    }
    else
    {
        g_gyro_frame_has_temp = 0U;
    }
    g_gyro_frame_target = &g_gyro_scratch;
    g_gyro_frame_mode = frame_mode;
    g_gyro_frame_cyc = Timebase_Cycles();   /* lenh doc bi hoan -> moc nay la luc doc that */
    g_gyro_frame_active = 1U;
    g_imu_dma_target = &g_gyro_scratch;

    st = HAL_I2C_Mem_Read_DMA(hi2c3_IMU,
                              BMX160_ADDRESS,
                              reg,
                              I2C_MEMADD_SIZE_8BIT,
                              buf,
                              len);
    if (st != HAL_OK)
    {
        g_gyro_frame_target = NULL;
        g_gyro_frame_mode = 0U;
        g_gyro_frame_active = 0U;
        g_imu_dma_target = NULL;
        g_imu_dma_req = IMU_DMA_REQ_NONE;
    }

    return st;
}

HAL_StatusTypeDef IMU_ReadScheduled(uint8_t read_accel, uint8_t read_mag)
{
    HAL_StatusTypeDef st;
    uint32_t primask;

    /* Bus dang ban (baro / frame truoc): hoan lai, doc ngay khi DMA do xong.
     * Neu van con 1 lenh hoan chua chay -> mat 1 mau (gop co accel/mag).
     * Khoa ngat: callback I2C (prio 0) co the chen vao TIM6 (prio 1). */
    primask = __get_PRIMASK();
    __disable_irq();
    if (g_imu_dma_req != IMU_DMA_REQ_NONE)
    {
        if (g_gyro_read_pending != 0U)
        {
            imu_queue_stats.dropped++;
        }
        g_gyro_read_pending = 1U;
        g_pending_accel |= read_accel;
        g_pending_mag |= read_mag;
        imu_queue_stats.deferred++;
        __set_PRIMASK(primask);
        return HAL_BUSY;
    }
    __set_PRIMASK(primask);

    st = imu_start_gyro_frame(read_accel, read_mag);
    if (st != HAL_OK)
    {
        imu_queue_stats.start_errors++;
    }
    return st;
}

static void imu_service_pending_read(void)
{
    uint8_t accel, mag;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    if ((g_gyro_read_pending == 0U) || (g_imu_dma_req != IMU_DMA_REQ_NONE))
    {
        __set_PRIMASK(primask);
        return;
    }
    accel = g_pending_accel;
    mag = g_pending_mag;
    g_gyro_read_pending = 0U;
    g_pending_accel = 0U;
    g_pending_mag = 0U;
    __set_PRIMASK(primask);

    if (imu_start_gyro_frame(accel, mag) != HAL_OK)
    {
        imu_queue_stats.start_errors++;
    }
}

/* Day mau vua giai ma vao hang doi + bao main loop. Goi trong ngat DMA. */
static void imu_finish_gyro_frame(void)
{
    const uint8_t mode = g_gyro_frame_mode;
    const uint8_t head = g_sample_head;
    const uint8_t next = (uint8_t)((head + 1U) % IMU_SAMPLE_QUEUE_LEN);

    g_gyro_frame_target = NULL;
    g_gyro_frame_mode = 0U;
    g_gyro_frame_active = 0U;

    if (next == g_sample_tail)
    {
        /* Main loop bi chan > 20 ms: bo mau moi nhat */
        imu_queue_stats.overflow++;
    }
    else
    {
        g_sample_queue[head].data = g_gyro_scratch;
        g_sample_queue[head].data.t_cyc = g_gyro_frame_cyc;
        g_sample_queue[head].mode = mode;
        __DMB();
        g_sample_head = next;
        g_last_sample_ms = HAL_GetTick();
        imu_queue_stats.pushed++;
        {
            const uint8_t depth =
                (uint8_t)((next + IMU_SAMPLE_QUEUE_LEN - g_sample_tail) % IMU_SAMPLE_QUEUE_LEN);
            if (depth > imu_queue_stats.max_depth)
                imu_queue_stats.max_depth = depth;
        }
    }
    Scheduler_SetFlagFromISR(FLAG_GYRO_UPDATE);
}

uint8_t IMU_PopSample(IMU_Data_t *dst, uint8_t *mode)
{
    const uint8_t tail = g_sample_tail;
    const IMU_QueuedSample_t *s;

    if ((dst == NULL) || (tail == g_sample_head))
    {
        return 0U;
    }

    s = &g_sample_queue[tail];
    dst->t_cyc = s->data.t_cyc;
    dst->temp_c = s->data.temp_c;
    dst->temp_seq = s->data.temp_seq;
    dst->gx = s->data.gx;
    dst->gy = s->data.gy;
    dst->gz = s->data.gz;
    if (s->mode >= 1U)
    {
        dst->ax = s->data.ax;
        dst->ay = s->data.ay;
        dst->az = s->data.az;
    }
    if (s->mode == 2U)
    {
        dst->mx = s->data.mx;
        dst->my = s->data.my;
        dst->mz = s->data.mz;
    }
    if (mode != NULL)
    {
        *mode = s->mode;
    }

    __DMB();
    g_sample_tail = (uint8_t)((tail + 1U) % IMU_SAMPLE_QUEUE_LEN);
    imu_queue_stats.popped++;
    return 1U;
}
/* Note: chained helpers removed - combined frame reads used instead. */

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    IMU_Data_t *imu_target;
    Baro_Data_t *baro_target;
    IMU_DMA_Request_t req;

    if (hi2c != hi2c3_IMU)
    {
        return;
    }

    imu_target = g_imu_dma_target;
    baro_target = g_baro_dma_target;
    req = g_imu_dma_req;

    g_imu_dma_req = IMU_DMA_REQ_NONE;
    g_imu_dma_target = NULL;
    g_baro_dma_target = NULL;

    if ((imu_target == NULL) && (baro_target == NULL))
    {
        imu_service_pending_read();
        return;
    }

    if (req == IMU_DMA_REQ_GYRO)
    {
        if (imu_target != NULL)
        {
            if (g_gyro_frame_active && (imu_target == g_gyro_frame_target) && (g_gyro_frame_mode != 0U))
            {
                /* Combined scheduled frame: parse combined frame buffer.
                 * Note: when reading mag+gyro+accel starting at BMX160_REG_MAG_DATA_0
                 * the order in the I2C stream is MAG (offset 0), GYRO (offset = 0x0C-0x04),
                 * ACCEL (offset = 0x12-0x04). For the gyro+accel-only case the stream
                 * starts at GYRO (offset 0) followed by ACCEL.
                 */
                const uint8_t *frame = g_imu_dma_frame_buf;
                if (g_gyro_frame_mode == 2U)
                {
                    const uint8_t *mag_frame = frame; /* starts at BMX160_REG_MAG_DATA_0 */
                    const uint8_t gyro_offset = (uint8_t)(BMX160_REG_GYRO_DATA_0 - BMX160_REG_MAG_DATA_0);
                    const uint8_t accel_offset = (uint8_t)(BMX160_REG_ACCEL_DATA_0 - BMX160_REG_MAG_DATA_0);
                    const uint8_t *gyro_frame = frame + gyro_offset;
                    const uint8_t *accel_frame = frame + accel_offset;

                    imu_apply_gyro(imu_target, gyro_frame);
                    imu_apply_accel(imu_target, accel_frame);
                    imu_apply_magnetic(imu_target, mag_frame);
                }
                else /* mode == 1: gyro + accel starting at GYRO reg */
                {
                    imu_apply_gyro(imu_target, frame);
                    imu_apply_accel(imu_target, frame + BMX160_GYRO_LEN);
                    if (g_gyro_frame_has_temp != 0U)
                    {
                        const uint8_t *tp = frame + (BMX160_REG_TEMP_0 - BMX160_REG_GYRO_DATA_0);
                        const int16_t traw = (int16_t)(tp[0] | (tp[1] << 8));
                        if ((uint16_t)traw != 0x8000U)
                        {
                            imu_target->temp_c = 23.0f + (float)traw / 512.0f;
                            imu_target->temp_seq++;
                        }
                        g_gyro_frame_has_temp = 0U;
                    }
                }

                imu_finish_gyro_frame();
            }
            else
            {
                /* Single gyro-only transaction */
                imu_apply_gyro(imu_target, g_imu_dma_gyro_buf);
                imu_finish_gyro_frame();
            }
        }
    }
    /* Standalone ACCEL/MAG transactions are intentionally not processed here
     * because accel and mag are handled together with gyro in the combined
     * scheduled frame branch above. This avoids duplicate parsing. */
    else if (req == IMU_DMA_REQ_BARO)
    {
        if (baro_target != NULL)
        {
            imu_apply_baro(baro_target, g_baro_dma_buf);
        }
    }

    /* Bus vua ranh: chay lenh doc gyro bi hoan (neu co) */
    imu_service_pending_read();
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == hi2c3_IMU)
    {
        imu_queue_stats.i2c_errors++;
        g_imu_dma_req = IMU_DMA_REQ_NONE;
        g_imu_dma_target = NULL;
        g_baro_dma_target = NULL;
        g_gyro_frame_target = NULL;
        g_gyro_frame_mode = 0U;
        g_gyro_frame_active = 0U;
        imu_service_pending_read();
    }
}