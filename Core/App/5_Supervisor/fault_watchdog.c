/* =====================================================================
 * fault_watchdog.c - watchdog mau IMU
 *   Tan so  : moi vong main loop
 *   Vao     : IMU_MsSinceLastSample()
 *   Ra      : khoi phuc bus I2C3; > IMU_STALL_CUT_MS: tat motor + SAFETY
 *   Goi boi : main.c (main loop)
 * ===================================================================== */
#include "5_Supervisor/fault_watchdog.h"
#include "flight_system.h"
#include "RF24/rf24.h"
#include "main.h"

/* ---------------- Watchdog mau IMU ----------------
 * Rate loop, ESC_Output, NRF24_Send deu chay theo mau gyro (DMA I2C3). DMA ket
 * (va dap, sut ap cam bien giu SCL/SDA) -> tat ca dung, PWM giu gia tri cuoi
 * -> motor quay mai, mat telemetry, can dieu khien vo tac dung.
 *   > IMU_STALL_RECOVER_MS khong co mau: khoi phuc bus (moi IMU_RECOVER_RETRY_MS)
 *   > IMU_STALL_CUT_MS hoac cam bien mat cau hinh: tat motor + SAFETY (phai gat
 *     cong tac ve SAFETY roi moi ARM lai), van gui telemetry de PC thay. */
#define IMU_STALL_RECOVER_MS   15U    /* 12 mau 800 Hz */
#define IMU_STALL_CUT_MS       100U
#define IMU_RECOVER_RETRY_MS   50U
#define IMU_STALL_TELEM_MS     20U    /* gui telemetry thay rate loop khi ket */

volatile uint32_t g_imu_stall_cut_count = 0U;

static void imu_stall_cut_motors(ControlSystem_t *sys)
{
    Scheduler_ForceSafetyMode(1U);
    ESC_Force(&sys->signals.u_esc);
    ESC_Output(&sys->signals.u_esc);
    sys->signals.thrust_sp = 0.0f;
}

void Scheduler_ImuWatchdog(SchedulerContext_t *ctx)
{
    static uint8_t stalled = 0U;
    static uint8_t motors_cut = 0U;
    static uint32_t last_recover_ms = 0U;
    static uint32_t last_telem_ms = 0U;
    ControlSystem_t *sys = (ControlSystem_t *)ctx->sys;
    const uint32_t age = IMU_MsSinceLastSample();
    const uint32_t now = HAL_GetTick();

    if (age < IMU_STALL_RECOVER_MS)
    {
        stalled = 0U;
        motors_cut = 0U;
        return;
    }

    if (stalled == 0U)
    {
        stalled = 1U;
        last_recover_ms = now - IMU_RECOVER_RETRY_MS;   /* thu ngay lan dau */
    }

    if ((now - last_recover_ms) >= IMU_RECOVER_RETRY_MS)
    {
        last_recover_ms = now;
        if ((IMU_BusRecover() != HAL_OK) && (motors_cut == 0U))
        {
            /* Cam bien da reset (mat cau hinh): mau doc duoc se sai -> khong bay tiep */
            motors_cut = 1U;
            g_imu_stall_cut_count++;
            imu_stall_cut_motors(sys);
        }
    }

    if ((motors_cut == 0U) && (IMU_MsSinceLastSample() >= IMU_STALL_CUT_MS))
    {
        motors_cut = 1U;
        g_imu_stall_cut_count++;
        imu_stall_cut_motors(sys);
    }

    if (motors_cut != 0U)
    {
        /* Giu motor tat (phong co cho nao xuat lai PWM) */
        ESC_Force(&sys->signals.u_esc);
        ESC_Output(&sys->signals.u_esc);
        if ((now - last_telem_ms) >= IMU_STALL_TELEM_MS)
        {
            last_telem_ms = now;
            NRF24_Send();
        }
    }
}
