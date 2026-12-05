#include "imu.h"
#include "Config/vehicle_params.h"
#include "accel_offset.h"
#include "i2c.h"
#include "6_Runtime/scheduler.h"
#include "6_Runtime/timebase.h"
#include "5_Supervisor/fault_report.h"
#include "main.h"
#include "string.h"
#include "stdbool.h"
#include "math.h"

I2C_HandleTypeDef *hi2c3_IMU      = &hi2c3;

#define IMU_I2C_TIMEOUT_MS 20U
#define IMU_I2C_PROBE_TIMEOUT_MS 2U
#define I2C_RECOVERY_HALF_US 5U
#define BMM150_WAIT_TIMEOUT_MS 50U

static BMX160_t g_bmx160;
static BMP388_t g_bmp388;

/* ============================================================
 *                    MAG CALIB (RAM)
 * ============================================================ */
typedef struct {
    float off[3];
    float m[9];
    uint16_t crc;
    uint8_t from_pc;
} MagCal_t;

static MagCal_t g_mag_cal[2];
static volatile uint8_t g_mag_cal_idx = 0U;
static uint8_t g_mag_cal_ready = 0U;

static int16_t mag_cal_q(float v, float scale)
{
    const float r = roundf(v * scale);
    return (int16_t)((r > 32767.0f) ? 32767.0f : ((r < -32768.0f) ? -32768.0f : r));
}

static uint16_t mag_cal_crc(const int16_t q[MAG_CAL_N_VALUES])
{
    uint16_t crc = 0U;
    for (uint8_t i = 0U; i < MAG_CAL_N_VALUES; i++)
    {
        const uint16_t v = (uint16_t)q[i];
        crc = (uint16_t)(crc * 31U + (v & 0xFFU));
        crc = (uint16_t)(crc * 31U + (v >> 8));
    }
    return crc;
}

static void mag_cal_publish(const float off[3], const float m[9], uint16_t crc, uint8_t from_pc)
{
    const uint8_t next = (uint8_t)(g_mag_cal_idx ^ 1U);
    MagCal_t *c = &g_mag_cal[next];
    memcpy(c->off, off, sizeof(c->off));
    memcpy(c->m, m, sizeof(c->m));
    c->crc = crc;
    c->from_pc = from_pc;
    __DMB();
    g_mag_cal_idx = next;
}

void IMU_MagCalDefault(void)
{
    const float off[3] = { MAG_OX, MAG_OY, MAG_OZ };
    const float m[9] = { MAG_M11, MAG_M12, MAG_M13,
                         MAG_M21, MAG_M22, MAG_M23,
                         MAG_M31, MAG_M32, MAG_M33 };
    int16_t q[MAG_CAL_N_VALUES];
    for (uint8_t i = 0U; i < 3U; i++)
        q[i] = mag_cal_q(off[i], MAG_CAL_OFFSET_SCALE);
    for (uint8_t i = 0U; i < 9U; i++)
        q[3U + i] = mag_cal_q(m[i], MAG_CAL_MATRIX_SCALE);
    mag_cal_publish(off, m, mag_cal_crc(q), 0U);
}

uint8_t IMU_MagCalSet(const int16_t q[MAG_CAL_N_VALUES])
{
    float off[3];
    float m[9];
    for (uint8_t i = 0U; i < 3U; i++)
    {
        off[i] = (float)q[i] / MAG_CAL_OFFSET_SCALE;
        if (fabsf(off[i]) > MAG_CAL_OFFSET_MAX_UT)
            return 0U;
    }
    for (uint8_t i = 0U; i < 9U; i++)
    {
        m[i] = (float)q[3U + i] / MAG_CAL_MATRIX_SCALE;
        const uint8_t diag = (uint8_t)((i % 4U) == 0U);
        if ((diag != 0U) && ((m[i] < MAG_CAL_DIAG_MIN) || (m[i] > MAG_CAL_DIAG_MAX)))
            return 0U;
        if ((diag == 0U) && (fabsf(m[i]) > MAG_CAL_OFFDIAG_MAX))
            return 0U;
    }
    mag_cal_publish(off, m, mag_cal_crc(q), 1U);
    return 1U;
}

uint16_t IMU_MagCalCrc(void)
{
    return g_mag_cal[g_mag_cal_idx].crc;
}

uint8_t IMU_MagCalFromPc(void)
{
    return g_mag_cal[g_mag_cal_idx].from_pc;
}

typedef enum {
    IMU_REQ_NONE = 0,
    IMU_REQ_GYRO,
    IMU_REQ_ACCEL,
    IMU_REQ_MAG,
    IMU_REQ_BARO
} IMU_BusRequest_t;

static volatile IMU_BusRequest_t g_imu_bus_req = IMU_REQ_NONE;
static IMU_Data_t *g_imu_rx_target = NULL;
static Baro_Data_t *g_baro_rx_target = NULL;
static IMU_Data_t *g_gyro_frame_target = NULL;
static uint8_t g_gyro_frame_active = 0U;
static uint8_t g_gyro_frame_mode = 0U;
static uint32_t g_gyro_frame_cyc = 0U;
static uint8_t g_imu_rx_gyro_buf[BMX160_GYRO_LEN];
static uint8_t g_imu_rx_accel_buf[BMX160_ACCEL_LEN];
static uint8_t g_imu_rx_mag_buf[BMX160_MAG_LEN];
static uint8_t g_imu_rx_frame_buf[BMX160_TEMP_FRAME_LEN];
static uint8_t g_gyro_frame_has_temp = 0U;
static uint8_t g_temp_div = 0U;
static uint8_t g_baro_rx_buf[BMP388_LEN];

/* ============================================================
 *                     HANG DOI MAU GYRO
 * ============================================================ */
#define IMU_SAMPLE_QUEUE_LEN  16U

typedef struct {
    IMU_Data_t data;
    uint8_t    mode;
} IMU_QueuedSample_t;

static IMU_QueuedSample_t g_sample_queue[IMU_SAMPLE_QUEUE_LEN];
static volatile uint8_t g_sample_head = 0U;
static volatile uint8_t g_sample_tail = 0U;
static IMU_Data_t g_gyro_scratch;

static volatile uint8_t g_gyro_read_pending = 0U;
static volatile uint8_t g_pending_accel = 0U;
static volatile uint8_t g_pending_mag = 0U;

IMU_QueueStats_t imu_queue_stats;

static volatile uint32_t g_last_sample_ms = 0U;
static volatile uint8_t  g_frozen_n = 0U;
static float             g_frozen_prev[6];

static void imu_service_pending_read(void);

static uint8_t imu_claim_bus(IMU_BusRequest_t req, uint8_t respect_pending)
{
    uint32_t primask = __get_PRIMASK();
    uint8_t ok = 0U;

    __disable_irq();
    if ((g_imu_bus_req == IMU_REQ_NONE) &&
        ((respect_pending == 0U) || (g_gyro_read_pending == 0U)) &&
        (HAL_I2C_GetState(hi2c3_IMU) == HAL_I2C_STATE_READY) &&
        (__HAL_I2C_GET_FLAG(hi2c3_IMU, I2C_FLAG_BUSY) == RESET))
    {
        g_imu_bus_req = req;
        ok = 1U;
    }
    __set_PRIMASK(primask);
    return ok;
}

static HAL_StatusTypeDef baro_start_read(Baro_Data_t *target)
{
    HAL_StatusTypeDef st;

    if ((target == NULL) || (imu_claim_bus(IMU_REQ_BARO, 1U) == 0U))
    {
        return HAL_BUSY;
    }

    g_baro_rx_target = target;

    st = HAL_I2C_Mem_Read_IT(hi2c3_IMU,
                              BMP388_ADDRESS,
                              BMP388_REG_DATA,
                              I2C_MEMADD_SIZE_8BIT,
                              g_baro_rx_buf,
                              BMP388_LEN);
    if (st != HAL_OK)
    {
        g_baro_rx_target = NULL;
        g_imu_bus_req = IMU_REQ_NONE;
    }

    return st;
}

static void imu_delay_us(uint32_t us)
{
    const uint32_t t0 = Timebase_Cycles();
    const uint32_t n = us * (SystemCoreClock / 1000000U);
    while ((Timebase_Cycles() - t0) < n)
    {
    }
}

static uint8_t I2C_BusRecovery(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull  = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;

    GPIO_InitStruct.Pin = IMU_CLK_Pin;
    HAL_GPIO_Init(IMU_CLK_GPIO_Port, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = IMU_SDA_Pin;
    HAL_GPIO_Init(IMU_SDA_GPIO_Port, &GPIO_InitStruct);

    HAL_GPIO_WritePin(IMU_SDA_GPIO_Port, IMU_SDA_Pin, GPIO_PIN_SET);
    imu_delay_us(I2C_RECOVERY_HALF_US);

    for (int i = 0; i < 9; i++)
    {
        HAL_GPIO_WritePin(IMU_CLK_GPIO_Port, IMU_CLK_Pin, GPIO_PIN_RESET);
        imu_delay_us(I2C_RECOVERY_HALF_US);

        HAL_GPIO_WritePin(IMU_CLK_GPIO_Port, IMU_CLK_Pin, GPIO_PIN_SET);
        imu_delay_us(I2C_RECOVERY_HALF_US);
    }

    HAL_GPIO_WritePin(IMU_SDA_GPIO_Port, IMU_SDA_Pin, GPIO_PIN_RESET);
    imu_delay_us(I2C_RECOVERY_HALF_US);
    HAL_GPIO_WritePin(IMU_CLK_GPIO_Port, IMU_CLK_Pin, GPIO_PIN_SET);
    imu_delay_us(I2C_RECOVERY_HALF_US);
    HAL_GPIO_WritePin(IMU_SDA_GPIO_Port, IMU_SDA_Pin, GPIO_PIN_SET);
    imu_delay_us(I2C_RECOVERY_HALF_US);

    return (uint8_t)((HAL_GPIO_ReadPin(IMU_SDA_GPIO_Port, IMU_SDA_Pin) == GPIO_PIN_SET) &&
                     (HAL_GPIO_ReadPin(IMU_CLK_GPIO_Port, IMU_CLK_Pin) == GPIO_PIN_SET));
}

static uint8_t imu_bus_reset(void)
{
    (void)HAL_I2C_DeInit(hi2c3_IMU);
    const uint8_t lines_ok = I2C_BusRecovery();
    (void)HAL_I2C_Init(hi2c3_IMU);
    return lines_ok;
}

static HAL_StatusTypeDef imu_probe_read(uint16_t addr, uint8_t reg, uint8_t *data)
{
    if (__HAL_I2C_GET_FLAG(hi2c3_IMU, I2C_FLAG_BUSY) != RESET)
        return HAL_BUSY;
    return HAL_I2C_Mem_Read(hi2c3_IMU, addr, reg, I2C_MEMADD_SIZE_8BIT,
                            data, 1U, IMU_I2C_PROBE_TIMEOUT_MS);
}

static HAL_StatusTypeDef imu_i2c_check(HAL_StatusTypeDef st)
{
    if (st != HAL_OK)
        (void)Fault_Hal(FAULT_I2C3, st, HAL_I2C_GetError(hi2c3_IMU));
    return st;
}

static HAL_StatusTypeDef imu_mem_write(uint16_t addr, uint8_t reg, uint8_t *data, uint16_t len)
{
    return imu_i2c_check(HAL_I2C_Mem_Write(hi2c3_IMU, addr, reg, I2C_MEMADD_SIZE_8BIT,
                                           data, len, IMU_I2C_TIMEOUT_MS));
}

static HAL_StatusTypeDef imu_mem_read(uint16_t addr, uint8_t reg, uint8_t *data, uint16_t len)
{
    return imu_i2c_check(HAL_I2C_Mem_Read(hi2c3_IMU, addr, reg, I2C_MEMADD_SIZE_8BIT,
                                          data, len, IMU_I2C_TIMEOUT_MS));
}

static HAL_StatusTypeDef bmx160_write(uint8_t reg, uint8_t data)
{
    return imu_mem_write(BMX160_ADDRESS, reg, &data, 1U);
}

static HAL_StatusTypeDef bmx160_read(uint8_t reg, uint8_t *data)
{
    return imu_mem_read(BMX160_ADDRESS, reg, data, 1U);
}

static uint8_t bmx160_check_id(void)
{
    uint8_t id = 0;
    bmx160_read(BMX160_REG_CHIP_ID, &id);
    return id;
}

static uint8_t bmx160_read_pmu(void)
{
    uint8_t status = 0;
    bmx160_read(BMX160_REG_PMU_STATUS, &status);
    return status;
}

static uint8_t bmx160_pmu_ok(uint8_t pmu)
{
    return (uint8_t)((((pmu >> 4) & 0x03U) == 0x01U) && (((pmu >> 2) & 0x03U) == 0x01U));
}

static void bmx160_soft_reset(void)
{
    bmx160_write(BMX160_REG_COMMAND, 0xB6);
    HAL_Delay(20);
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
    (void)imu_mem_write(BMX160_ADDRESS, BMX160_REG_MAGN_IF_1, &reg, 1U);

    const uint32_t wait_start = HAL_GetTick();
    while ((HAL_GetTick() - wait_start) < BMM150_WAIT_TIMEOUT_MS)
    {
        uint8_t status = bmx160_read_pmu();
        if ((status & 0x04) == 0x04) {
            break;
        }
    }
    HAL_Delay(1);
    (void)imu_mem_read(BMX160_ADDRESS, BMX160_REG_MAG_DATA_0, buf, len);
}

static void bmm150_write(uint8_t reg, uint8_t data) {
    (void)imu_mem_write(BMX160_ADDRESS, BMX160_REG_MAGN_IF_3, &data, 1U);
    (void)imu_mem_write(BMX160_ADDRESS, BMX160_REG_MAGN_IF_2, &reg, 1U);

    const uint32_t wait_start = HAL_GetTick();
    while ((HAL_GetTick() - wait_start) < BMM150_WAIT_TIMEOUT_MS)
    {
        uint8_t status = bmx160_read_pmu();
        if ((status & 0x04) == 0x04) {
            break;
        }
    }
}

static void bmm150_read_trim(BMX160_t *t) {
    uint8_t buf[2];

    bmm150_read(0x5D, buf, 2);
    t->trim.dig_x1 = (int8_t) buf[0];
    t->trim.dig_y1 = (int8_t) buf[1];
    bmm150_read(0x62, buf, 2);
    t->trim.dig_z4 = (int16_t) ((buf[1] << 8) | buf[0]);

    bmm150_read(0x64, buf, 2);
    t->trim.dig_x2 = (int8_t) buf[0];
    t->trim.dig_y2 = (int8_t) buf[1];

    bmm150_read(0x68, buf, 2);
    t->trim.dig_z2 = (int16_t) ((buf[1] << 8) | buf[0]);

    bmm150_read(0x6A, buf, 2);
    t->trim.dig_z1 = (uint16_t) ((buf[1] << 8) | buf[0]);

    bmm150_read(0x6C, buf, 2);
    t->trim.dig_xyz1 = (uint16_t) ((buf[1] << 8) | buf[0]);

    bmm150_read(0x6E, buf, 2);
    t->trim.dig_z3 = (int16_t) ((buf[1] << 8) | buf[0]);

    bmm150_read(0x70, buf, 2);
    t->trim.dig_xy2 = (int8_t) buf[0];
    t->trim.dig_xy1 = buf[1];
}

static uint32_t bmp388_configure(uint8_t soft_reset)
{
    uint8_t cmd;

    if (soft_reset != 0U)
    {
        cmd = BMP388_CMD_SOFT_RESET;
        (void)imu_mem_write(BMP388_ADDRESS, BMP388_REG_CMD, &cmd, 1U);
        HAL_Delay(BMP388_SOFT_RESET_MS);
    }

    cmd = 0x00U;
    (void)imu_mem_write(BMP388_ADDRESS, BMP388_REG_PWR_CTRL, &cmd, 1U);
    HAL_Delay(2);

    cmd = BMP388_REG_OSR_VALUE;
    (void)imu_mem_write(BMP388_ADDRESS, BMP388_REG_OSR, &cmd, 1U);
    HAL_Delay(2);

    cmd = BMP388_REG_ODR_VALUE;
    (void)imu_mem_write(BMP388_ADDRESS, BMP388_REG_ODR, &cmd, 1U);
    HAL_Delay(2);

    cmd = BMP388_REG_CONFIG_VALUE;
    (void)imu_mem_write(BMP388_ADDRESS, BMP388_REG_CONFIG, &cmd, 1U);
    HAL_Delay(2);

    cmd = BMP388_REG_PWR_CTRL_VALUE;
    (void)imu_mem_write(BMP388_ADDRESS, BMP388_REG_PWR_CTRL, &cmd, 1U);
    HAL_Delay(2);

    uint8_t es[2] = { 0xFFU, 0xFFU };
    uint8_t pwr = 0x00U;
    const HAL_StatusTypeDef st1 = imu_mem_read(BMP388_ADDRESS, BMP388_REG_ERR, es, 2U);
    const HAL_StatusTypeDef st2 = imu_mem_read(BMP388_ADDRESS, BMP388_REG_PWR_CTRL, &pwr, 1U);
    const uint32_t regs = ((uint32_t)es[0] << 16) | ((uint32_t)es[1] << 8) | pwr;

    if ((st1 == HAL_OK) && (st2 == HAL_OK) &&
        ((es[0] & BMP388_ERR_MASK) == 0U) && (pwr == BMP388_REG_PWR_CTRL_VALUE))
        return 0U;
    return regs | 0x01000000UL;
}

DrvStatus_t IMU_InitBmp388(void) {
    DrvStatus_t result = DRV_OK;
    uint8_t chip_id = 0U;
    const HAL_StatusTypeDef id_st = imu_mem_read(BMP388_ADDRESS, BMP388_REG_CHIP_ID, &chip_id, 1U);
    if ((id_st != HAL_OK) || (chip_id != 0x50U))
    {
        result = (id_st != HAL_OK) ? Fault_FromHal(id_st) : DRV_ERR_DATA;
        Fault_Report(FAULT_IMU_INIT, result, ((uint32_t)BMP388_ADDRESS << 8) | chip_id);
        return result;
    }

    uint32_t fail = bmp388_configure(0U);
    for (uint8_t attempt = 1U; (fail != 0U) && (attempt <= BMP388_INIT_RETRIES); attempt++)
    {
        Fault_Report(FAULT_IMU_INIT, DRV_ERR_DATA, (fail & 0x00FFFFFFUL) | ((uint32_t)attempt << 24));
        fail = bmp388_configure(1U);
    }
    if (fail != 0U)
    {
        result = DRV_ERR_DATA;
        Fault_Report(FAULT_IMU_INIT, result,
                     (fail & 0x00FFFFFFUL) | ((uint32_t)(BMP388_INIT_RETRIES + 1U) << 24));
    }

    uint8_t data[30] = {0};
    HAL_StatusTypeDef cal_st = HAL_ERROR;
    for (uint8_t attempt = 0U; (attempt < 3U) && (cal_st != HAL_OK); attempt++)
    {
        cal_st = imu_mem_read(BMP388_ADDRESS, BMP388_REG_CALIB_DATA, &data[0], 21U);
        if (cal_st != HAL_OK)
            HAL_Delay(2);
    }
    if (cal_st != HAL_OK)
    {
        Fault_Report(FAULT_IMU_INIT, DRV_ERR_BUS, BMP388_ADDRESS);
        memset(data, 0, sizeof(data));
        if (result == DRV_OK)
            result = DRV_ERR_BUS;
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

    g_bmp388.calib.par_t1 = NVM_PAR_T1 * 256.0f;
    g_bmp388.calib.par_t2 = NVM_PAR_T2 / (float) (1UL << 30);
    g_bmp388.calib.par_t3 = NVM_PAR_T3 / (float) (1ULL << 48);

    g_bmp388.calib.par_p1 = (NVM_PAR_P1 - (1 << 14)) / (float) (1 << 20);
    g_bmp388.calib.par_p2 = (NVM_PAR_P2 - (1 << 14)) / (float) (1 << 29);
    g_bmp388.calib.par_p3 = NVM_PAR_P3 / (float) (1ULL << 32);
    g_bmp388.calib.par_p4 = NVM_PAR_P4 / (float) (1ULL << 37);
    g_bmp388.calib.par_p5 = NVM_PAR_P5 * 8.0f;
    g_bmp388.calib.par_p6 = NVM_PAR_P6 / 64.0f;
    g_bmp388.calib.par_p7 = NVM_PAR_P7 / 256.0f;
    g_bmp388.calib.par_p8 = NVM_PAR_P8 / 32768.0f;
    g_bmp388.calib.par_p9 = NVM_PAR_P9 / (float) (1ULL << 48);
    g_bmp388.calib.par_p10 = NVM_PAR_P10 / (float) (1ULL << 48);
    g_bmp388.calib.par_p11 = NVM_PAR_P11 / 36893488147419103232.0f;
    return result;
}

static void imu_apply_baro(Baro_Data_t *baro, const uint8_t *data)
{
    uint32_t p_raw = (data[0]) | (data[1] << 8) | (data[2] << 16);
    int32_t t_raw = (int32_t)((data[3]) | (data[4] << 8) | (data[5] << 16));
    static uint32_t s_last_p_raw = 0xFFFFFFFFU;
    static int32_t  s_last_t_raw = -1;

    if ((p_raw == s_last_p_raw) && (t_raw == s_last_t_raw))
    {
        return;
    }
    s_last_p_raw = p_raw;
    s_last_t_raw = t_raw;

    float t_adc = (float)t_raw;
    float p_adc = (float)p_raw;

    const BMP388_Calib *c = &g_bmp388.calib;

    /* ============================================================
     *                        TEMPERATURE
     * ============================================================ */
    float dt = t_adc - c->par_t1;
    float dt2 = dt * dt;

    float temperature = dt * c->par_t2 + dt2 * c->par_t3;

    /* ============================================================
     *                         PRECOMPUTE
     * ============================================================ */
    float t  = temperature;
    float t2 = t * t;
    float t3 = t2 * t;

    float p  = p_adc;
    float p2 = p * p;
    float p3 = p2 * p;

    /* ============================================================
     *                          PRESSURE
     * ============================================================ */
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

DrvStatus_t IMU_ReadBaro(Baro_Data_t *baro)
{
    const HAL_StatusTypeDef st = baro_start_read(baro);
    if (st == HAL_OK)
        imu_queue_stats.baro_started++;
    else if (st != HAL_BUSY)
        (void)Fault_Hal(FAULT_I2C3, st, HAL_I2C_GetError(hi2c3_IMU));
    return Fault_FromHal(st);
}

/* ============================================================
 *                      BARO STALE CHECK
 * ============================================================ */
void IMU_BaroStaleCheck(const Baro_Data_t *baro)
{
    static uint16_t s_seq = 0U;
    static uint32_t s_ms = 0U;
    static uint8_t s_reported = 0U;
    const uint32_t now = HAL_GetTick();

    if (baro == NULL)
        return;
    if ((s_ms == 0U) || (baro->seq != s_seq))
    {
        s_seq = baro->seq;
        s_ms = now;
        s_reported = 0U;
        return;
    }
    if ((s_reported != 0U) || ((now - s_ms) < BARO_STALL_MS))
        return;

    s_reported = 1U;
    Fault_Report(FAULT_BARO_STALE, DRV_ERR_STALE, s_seq);
}

DrvStatus_t IMU_InitBmx160(void) {
    if (imu_bus_reset() == 0U)
    {
        Fault_Report(FAULT_IMU_INIT, DRV_ERR_BUS, (uint32_t)BMX160_ADDRESS << 8);
        return DRV_ERR_BUS;
    }
    HAL_Delay(10);
	memset(&g_bmx160.trim, 0, sizeof(g_bmx160.trim));
    bmx160_soft_reset();
    bmx160_write(BMX160_REG_COMMAND, BMX160_CMD_FLUSH_FIFO);
    const uint8_t id = bmx160_check_id();
    if (id != 0xD8)
    {
        Fault_Report(FAULT_IMU_INIT, DRV_ERR_DATA, ((uint32_t)BMX160_ADDRESS << 8) | id);
        return DRV_ERR_DATA;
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

    bmx160_write(BMX160_REG_ACCEL_CONFIG, BMX160_REG_ACCEL_CONFIG_VALUE);
    bmx160_write(BMX160_REG_ACCEL_RANGE,  BMX160_REG_ACCEL_RANGE_VALUE);

    bmx160_write(BMX160_REG_GYRO_CONFIG,  BMX160_REG_GYRO_CONFIG_VALUE);
    bmx160_write(BMX160_REG_GYRO_RANGE,   BMX160_REG_GYRO_RANGE_VALUE);

#if BMX160_FOC_ENABLE
    bmx160_write(BMX160_REG_FOC_CONF, BMX160_REG_FOC_CONF_VALUE);
    bmx160_write(BMX160_REG_OFFSET_6, BMX160_REG_OFFSET_6_VALUE);
#else
    bmx160_write(BMX160_REG_OFFSET_6, BMX160_REG_OFFSET_6_DISABLED);
#endif
    bmx160_write(BMX160_REG_COMMAND, BMX160_CMD_MAG_NORMAL_MODE);
    HAL_Delay(1);
    bmx160_write(BMX160_REG_MAGN_IF_0, 0x83);
    HAL_Delay(1);

    bmm150_write(0x4B, 0x01);
    HAL_Delay(3);
    bmm150_read_trim(&g_bmx160);
    bmm150_write(0x4C, 0x00);
    bmm150_write(0x51, 0x04);
    bmm150_write(0x52, 0x0E);

    bmx160_write(BMX160_REG_MAGN_IF_3, BMX160_MAG_IF_3_DATA_MODE);
    bmx160_write(BMX160_REG_MAGN_IF_2, BMX160_MAG_IF_2_DATA_MODE);
    bmx160_write(BMX160_REG_MAGN_IF_1, BMX160_MAG_IF_1_DATA_MODE);
    bmx160_write(BMX160_REG_MAGN_CONFIG, BMX160_REG_MAGN_CONFIG_VALUE);
    bmx160_write(BMX160_REG_MAGN_IF_0, BMX160_MAG_IF_0_DATA_MODE);
#if BMX160_FOC_ENABLE
    bmx160_write(BMX160_REG_COMMAND, BMX160_CMD_START_FOC);
    HAL_Delay(2);

    uint32_t foc_start = HAL_GetTick();
    uint8_t status = 0;
    do {
        HAL_Delay(5);
        bmx160_read(BMX160_REG_STATUS, &status);
    } while (((status & BMX160_STATUS_FOC_RDY) == 0U) &&
             ((HAL_GetTick() - foc_start) < BMX160_FOC_TIMEOUT_MS));
#endif

    const uint8_t pmu = bmx160_read_pmu();
    if (bmx160_pmu_ok(pmu) == 0U)
    {
        Fault_Report(FAULT_IMU_INIT, DRV_ERR_DATA,
                     FAULT_DET_IMU_PMU | ((uint32_t)BMX160_ADDRESS << 8) | pmu);
        return DRV_ERR_DATA;
    }
    return DRV_OK;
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

    imu_data->ay = -ax * 0.000244140625f * 9.807f + AccelOffset_Get(ACCEL_OFFSET_AXIS_Y);
    imu_data->ax = -ay * 0.000244140625f * 9.807f + AccelOffset_Get(ACCEL_OFFSET_AXIS_X);
    imu_data->az = az * 0.000244140625f * 9.807f + AccelOffset_Get(ACCEL_OFFSET_AXIS_Z);
}

static void imu_apply_magnetic(IMU_Data_t *imu_data, const uint8_t *data)
{
    int16_t raw_x, raw_y, raw_z;
    uint16_t raw_rhall;

    uint8_t lsb_x = (data[0] & 0xF8) >> 3;
    int8_t msb_x = (int8_t) data[1];
    raw_x = ((int16_t) (msb_x * 32)) | lsb_x;

    uint8_t lsb_y = (data[2] & 0xF8) >> 3;
    int8_t msb_y = (int8_t) data[3];
    raw_y = ((int16_t) (msb_y * 32)) | lsb_y;

    uint8_t lsb_z = (data[4] & 0xFE) >> 1;
    int8_t msb_z = (int8_t) data[5];
    raw_z = ((int16_t) (msb_z <<7)) | lsb_z;
    uint8_t lsb_r = (data[6] & 0xFC) >> 2;
    uint8_t msb_r = data[7];
    raw_rhall = ((uint16_t) msb_r << 6) | lsb_r;

    float comp_x = 0.0f;
    float comp_y = 0.0f;
    float comp_z = 0.0f;

    /* ============================================================
     *                             X
     * ============================================================ */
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

    /* ============================================================
     *                             Y
     * ============================================================ */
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

    /* ============================================================
     *                             Z
     * ============================================================ */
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

            if (comp_z > BMM150_POSITIVE_SATURATION_Z)
                comp_z = BMM150_POSITIVE_SATURATION_Z;

            if (comp_z < BMM150_NEGATIVE_SATURATION_Z)
                comp_z = BMM150_NEGATIVE_SATURATION_Z;

            comp_z /= 16.0f;
        }
    }

    /* ============================================================
     *                         Axis swap
     * ============================================================ */
    const MagCal_t *cal = &g_mag_cal[g_mag_cal_idx];
    imu_data->mag_chip[0] = comp_x;
    imu_data->mag_chip[1] = comp_y;
    imu_data->mag_chip[2] = comp_z;

    float mx = comp_x + cal->off[0];
    float my = comp_y + cal->off[1];
    float mz = comp_z + cal->off[2];

    float mx_cal = cal->m[0]*mx + cal->m[1]*my + cal->m[2]*mz;
    float my_cal = cal->m[3]*mx + cal->m[4]*my + cal->m[5]*mz;
    float mz_cal = cal->m[6]*mx + cal->m[7]*my + cal->m[8]*mz;

    imu_data->mx = my_cal;
    imu_data->my = mx_cal;
    imu_data->mz = -mz_cal;
}

DrvStatus_t IMU_Init(void) {
    if (g_mag_cal_ready == 0U)
    {
        IMU_MagCalDefault();
        g_mag_cal_ready = 1U;
    }
    Timebase_Init();
    const DrvStatus_t st_imu = IMU_InitBmx160();
    const DrvStatus_t st_baro = IMU_InitBmp388();
    g_last_sample_ms = HAL_GetTick();
    return (st_imu != DRV_OK) ? st_imu : st_baro;
}

uint32_t IMU_MsSinceLastSample(void)
{
    const uint32_t last = g_last_sample_ms;
    const uint32_t age = HAL_GetTick() - last;
    return (age > 0x7FFFFFFFUL) ? 0U : age;
}

void IMU_TouchSampleTimer(void)
{
    g_last_sample_ms = HAL_GetTick();
}

static void imu_clear_bus_state(void)
{
    __disable_irq();
    g_imu_bus_req = IMU_REQ_NONE;
    g_imu_rx_target = NULL;
    g_baro_rx_target = NULL;
    g_gyro_frame_target = NULL;
    g_gyro_frame_active = 0U;
    g_gyro_frame_mode = 0U;
    g_gyro_read_pending = 0U;
    g_pending_accel = 0U;
    g_pending_mag = 0U;
    g_frozen_n = 0U;
    __enable_irq();
}

DrvStatus_t IMU_BusRecover(void)
{
    uint8_t pmu = 0U;
    HAL_StatusTypeDef st = HAL_ERROR;

    HAL_NVIC_DisableIRQ(TIM6_DAC_IRQn);

    const uint8_t lines_ok = imu_bus_reset();

    imu_clear_bus_state();
    imu_queue_stats.bus_recoveries++;

    if (lines_ok != 0U)
        st = imu_probe_read(BMX160_ADDRESS, BMX160_REG_PMU_STATUS, &pmu);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);

    if (lines_ok == 0U)
        return DRV_ERR_BUS;
    if (st != HAL_OK)
        return Fault_FromHal(st);
    return (bmx160_pmu_ok(pmu) != 0U) ? DRV_OK : DRV_ERR_DATA;
}

DrvStatus_t IMU_RestartSensors(uint8_t which)
{
    DrvStatus_t st_imu = DRV_OK;
    DrvStatus_t st_baro = DRV_OK;
    uint8_t id = 0U;

    HAL_NVIC_DisableIRQ(TIM6_DAC_IRQn);
    imu_clear_bus_state();
    const uint8_t lines_ok = imu_bus_reset();
    if (lines_ok == 0U)
    {
        st_imu = DRV_ERR_BUS;
        st_baro = DRV_ERR_BUS;
    }
    if ((lines_ok != 0U) && ((which & IMU_RESTART_BMX160) != 0U))
    {
        if ((imu_probe_read(BMX160_ADDRESS, BMX160_REG_CHIP_ID, &id) == HAL_OK) && (id == 0xD8U))
            st_imu = IMU_InitBmx160();
        else
            st_imu = DRV_ERR_NACK;
    }
    if ((lines_ok != 0U) && ((which & IMU_RESTART_BMP388) != 0U))
    {
        id = 0U;
        if ((imu_probe_read(BMP388_ADDRESS, BMP388_REG_CHIP_ID, &id) == HAL_OK) && (id == 0x50U))
            st_baro = IMU_InitBmp388();
        else
            st_baro = DRV_ERR_NACK;
    }
    imu_clear_bus_state();
    g_last_sample_ms = HAL_GetTick();
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
    return (st_imu != DRV_OK) ? st_imu : st_baro;
}

DrvStatus_t IMU_Reinitialize(IMU_Data_t *imu_data)
{
    if (imu_data == NULL)
        return DRV_ERR_PARAM;

    (void)HAL_I2C_DeInit(hi2c3_IMU);

    g_imu_bus_req = IMU_REQ_NONE;
    g_imu_rx_target = NULL;
    g_baro_rx_target = NULL;
    g_gyro_frame_target = NULL;
    g_gyro_frame_active = 0U;
    g_gyro_frame_mode = 0U;
    memset(g_imu_rx_gyro_buf, 0, sizeof(g_imu_rx_gyro_buf));
    memset(g_imu_rx_accel_buf, 0, sizeof(g_imu_rx_accel_buf));
    memset(g_imu_rx_mag_buf, 0, sizeof(g_imu_rx_mag_buf));
    memset(g_imu_rx_frame_buf, 0, sizeof(g_imu_rx_frame_buf));
    memset(g_baro_rx_buf, 0, sizeof(g_baro_rx_buf));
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

    const DrvStatus_t st = IMU_Init();
    if (st != DRV_OK)
        return st;

    return IMU_CalibAccel(imu_data);
}

DrvStatus_t IMU_CalibAccel(IMU_Data_t *imu)
{
    uint8_t buf[BMX160_ACCEL_LEN];
    const int N = ACCEL_CALIB_SAMPLES;
    float sum = 0.0f;
    int ok_count = 0;
    IMU_Data_t tmp = {0};

    for (int i = 0; i < N; ++i) {
        if (imu_mem_read(BMX160_ADDRESS, BMX160_REG_ACCEL_DATA_0, buf, BMX160_ACCEL_LEN) == HAL_OK)
        {
            imu_apply_accel(&tmp, buf);
            sum += sqrtf(tmp.ax * tmp.ax + tmp.ay * tmp.ay + tmp.az * tmp.az);
            ok_count++;
        }

        HAL_Delay(6);
    }

    imu->g_est = (ok_count > 0) ? (sum / (float)ok_count) : 0.0f;
    imu->ax = tmp.ax;
    imu->ay = tmp.ay;
    imu->az = tmp.az;
    return (ok_count > 0) ? DRV_OK : DRV_ERR_BUS;
}

DrvStatus_t IMU_ReadMagBlocking(IMU_Data_t *imu_data)
{
    uint8_t buf[BMX160_MAG_LEN];

    const HAL_StatusTypeDef st = imu_mem_read(BMX160_ADDRESS, BMX160_REG_MAG_DATA_0, buf, BMX160_MAG_LEN);
    if (st != HAL_OK)
        return Fault_FromHal(st);

    imu_apply_magnetic(imu_data, buf);
    return DRV_OK;
}

static HAL_StatusTypeDef imu_start_gyro_frame(uint8_t read_accel, uint8_t read_mag)
{
    HAL_StatusTypeDef st;
    uint8_t reg;
    uint8_t *buf;
    uint16_t len;
    uint8_t frame_mode;

    if ((read_accel != 0U) && (read_mag != 0U))
    {
        frame_mode = 2U;
        reg = BMX160_REG_MAG_DATA_0;
        buf = g_imu_rx_frame_buf;
        len = BMX160_MAG_LEN + BMX160_GYRO_LEN + BMX160_ACCEL_LEN;
    }
    else if (read_accel != 0U)
    {
        frame_mode = 1U;
        reg = BMX160_REG_GYRO_DATA_0;
        buf = g_imu_rx_frame_buf;
        len = BMX160_GYRO_LEN + BMX160_ACCEL_LEN;
        if (g_temp_div >= BMX160_TEMP_EVERY_N_ACCEL)
        {
            len = BMX160_TEMP_FRAME_LEN;
        }
    }
    else
    {
        frame_mode = 0U;
        reg = BMX160_REG_GYRO_DATA_0;
        buf = g_imu_rx_gyro_buf;
        len = BMX160_GYRO_LEN;
    }

    if (imu_claim_bus(IMU_REQ_GYRO, 0U) == 0U)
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
    g_gyro_frame_cyc = Timebase_Cycles();
    g_gyro_frame_active = 1U;
    g_imu_rx_target = &g_gyro_scratch;

    st = HAL_I2C_Mem_Read_IT(hi2c3_IMU,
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
        g_imu_rx_target = NULL;
        g_imu_bus_req = IMU_REQ_NONE;
    }

    return st;
}

DrvStatus_t IMU_ReadScheduled(uint8_t read_accel, uint8_t read_mag)
{
    HAL_StatusTypeDef st;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    if (g_imu_bus_req != IMU_REQ_NONE)
    {
        if (g_gyro_read_pending != 0U)
        {
            imu_queue_stats.dropped++;
            Fault_Report(FAULT_IMU_DROP, DRV_ERR_BUSY, FAULT_DET_IMU_DROP_PENDING);
        }
        g_gyro_read_pending = 1U;
        g_pending_accel |= read_accel;
        g_pending_mag |= read_mag;
        imu_queue_stats.deferred++;
        __set_PRIMASK(primask);
        return DRV_ERR_BUSY;
    }
    __set_PRIMASK(primask);

    st = imu_start_gyro_frame(read_accel, read_mag);
    if (st != HAL_OK)
        (void)Fault_Hal(FAULT_IMU_START, st, HAL_I2C_GetError(hi2c3_IMU));
    return Fault_FromHal(st);
}

static void imu_service_pending_read(void)
{
    uint8_t accel, mag;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    if ((g_gyro_read_pending == 0U) || (g_imu_bus_req != IMU_REQ_NONE))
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

    const HAL_StatusTypeDef st = imu_start_gyro_frame(accel, mag);
    if (st != HAL_OK)
        (void)Fault_Hal(FAULT_IMU_START, st, HAL_I2C_GetError(hi2c3_IMU));
}

static uint8_t imu_frozen_check(const IMU_Data_t *d)
{
    const float v[6] = { d->gx, d->gy, d->gz, d->ax, d->ay, d->az };
    uint8_t same = 1U;
    for (uint8_t k = 0U; k < 6U; k++)
    {
        if (v[k] != g_frozen_prev[k])
            same = 0U;
        g_frozen_prev[k] = v[k];
    }
    if (same == 0U)
        g_frozen_n = 0U;
    else if (g_frozen_n < 0xFFU)
        g_frozen_n++;
    return (uint8_t)(g_frozen_n >= IMU_FROZEN_FRAMES);
}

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
        imu_queue_stats.overflow++;
        Fault_Report(FAULT_IMU_DROP, DRV_ERR_BUSY, FAULT_DET_IMU_DROP_QUEUE);
    }
    else
    {
        g_sample_queue[head].data = g_gyro_scratch;
        g_sample_queue[head].data.t_cyc = g_gyro_frame_cyc;
        g_sample_queue[head].mode = mode;
        __DMB();
        g_sample_head = next;
        if (imu_frozen_check(&g_gyro_scratch) == 0U)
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
    __DMB();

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
        dst->mag_chip[0] = s->data.mag_chip[0];
        dst->mag_chip[1] = s->data.mag_chip[1];
        dst->mag_chip[2] = s->data.mag_chip[2];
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

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    IMU_Data_t *imu_target;
    Baro_Data_t *baro_target;
    IMU_BusRequest_t req;

    if (hi2c != hi2c3_IMU)
    {
        return;
    }

    imu_target = g_imu_rx_target;
    baro_target = g_baro_rx_target;
    req = g_imu_bus_req;

    g_imu_bus_req = IMU_REQ_NONE;
    g_imu_rx_target = NULL;
    g_baro_rx_target = NULL;

    if ((imu_target == NULL) && (baro_target == NULL))
    {
        imu_service_pending_read();
        return;
    }

    if (req == IMU_REQ_GYRO)
    {
        if (imu_target != NULL)
        {
            if (g_gyro_frame_active && (imu_target == g_gyro_frame_target) && (g_gyro_frame_mode != 0U))
            {
                const uint8_t *frame = g_imu_rx_frame_buf;
                if (g_gyro_frame_mode == 2U)
                {
                    const uint8_t *mag_frame = frame;
                    const uint8_t gyro_offset = (uint8_t)(BMX160_REG_GYRO_DATA_0 - BMX160_REG_MAG_DATA_0);
                    const uint8_t accel_offset = (uint8_t)(BMX160_REG_ACCEL_DATA_0 - BMX160_REG_MAG_DATA_0);
                    const uint8_t *gyro_frame = frame + gyro_offset;
                    const uint8_t *accel_frame = frame + accel_offset;

                    imu_apply_gyro(imu_target, gyro_frame);
                    imu_apply_accel(imu_target, accel_frame);
                    imu_apply_magnetic(imu_target, mag_frame);
                }
                else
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
                imu_apply_gyro(imu_target, g_imu_rx_gyro_buf);
                imu_finish_gyro_frame();
            }
        }
    }
    else if (req == IMU_REQ_BARO)
    {
        if (baro_target != NULL)
        {
            imu_apply_baro(baro_target, g_baro_rx_buf);
        }
    }

    imu_service_pending_read();
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == hi2c3_IMU)
    {
        Fault_Report(FAULT_I2C3,
                     ((hi2c->ErrorCode & HAL_I2C_ERROR_AF) != 0U) ? DRV_ERR_NACK : DRV_ERR_BUS,
                     hi2c->ErrorCode);
        g_imu_bus_req = IMU_REQ_NONE;
        g_imu_rx_target = NULL;
        g_baro_rx_target = NULL;
        g_gyro_frame_target = NULL;
        g_gyro_frame_mode = 0U;
        g_gyro_frame_active = 0U;
        imu_service_pending_read();
    }
}