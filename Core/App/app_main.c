/* ============================================================
 *               APP: KHOI TAO + VONG LAP CHINH
 * ============================================================ */
#include "app_main.h"
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "flight_system.h"
#include "5_Supervisor/system_watchdog.h"
#include "IMU/imu.h"
#include "IMU/accel_offset.h"
#include "PWM/PWM.h"
#include "RF24/rf24.h"
#include "RF24/telem_vars.h"
#include "TOF/tof.h"
#include "Battery/battery.h"
#include "Receiver/receiver.h"
#include "GPS/gps.h"
#include <string.h>

ControlSystem_t sys = {0} ;

static uint32_t pending_flags = 0U;

/* ============================================================
 *                        RESET SENSOR
 * ============================================================ */
static float retained_pid_rate[3][3];
static float retained_pid_angle[3][3];
static float retained_pid_position[3][3];
static float retained_pid_velocity[3][3];

static void reset_sensor_and_control_state(void)
{
  DrvStatus_t imu_status;
  HAL_StatusTypeDef adc_status;

  PID_t *retained_rate_pids[3] = { &sys.rate_ctrl.p, &sys.rate_ctrl.q, &sys.rate_ctrl.r };
  PID_t *retained_angle_pids[3] = { &sys.angle_ctrl.roll, &sys.angle_ctrl.pitch, &sys.angle_ctrl.yaw };
  PID_t *retained_position_pids[3] = { &sys.position_ctrl.x, &sys.position_ctrl.y, &sys.position_ctrl.z };
  PID_t *retained_velocity_pids[3] = { &sys.velocity_ctrl.vx, &sys.velocity_ctrl.vy, &sys.velocity_ctrl.vz };

  for (uint8_t axis = 0U; axis < 3U; axis++)
  {
    retained_pid_rate[axis][0] = retained_rate_pids[axis]->kp;
    retained_pid_rate[axis][1] = retained_rate_pids[axis]->ki;
    retained_pid_rate[axis][2] = retained_rate_pids[axis]->kd;
    retained_pid_angle[axis][0] = retained_angle_pids[axis]->kp;
    retained_pid_angle[axis][1] = retained_angle_pids[axis]->ki;
    retained_pid_angle[axis][2] = retained_angle_pids[axis]->kd;
    retained_pid_position[axis][0] = retained_position_pids[axis]->kp;
    retained_pid_position[axis][1] = retained_position_pids[axis]->ki;
    retained_pid_position[axis][2] = retained_position_pids[axis]->kd;
    retained_pid_velocity[axis][0] = retained_velocity_pids[axis]->kp;
    retained_pid_velocity[axis][1] = retained_velocity_pids[axis]->ki;
    retained_pid_velocity[axis][2] = retained_velocity_pids[axis]->kd;
  }

  FlightMode_ForceSafety(0U);
  MotorOutput_SetZero(&sys.signals.u_esc);
  MotorOutput_Write(&sys.signals.u_esc);
  Scheduler_CommitSensorReset();

  if (HAL_TIM_Base_Stop_IT(&htim6) != HAL_OK)
  {
    return;
  }
  memset(&sys, 0, sizeof(sys));
  AccelOffset_Invalidate();
  MotorOutput_SetZero(&sys.signals.u_esc);
  MotorOutput_Write(&sys.signals.u_esc);

  imu_status = IMU_Reinitialize(&sys.sensor.imu);
  adc_status = Battery_Reinit();

  if (imu_status == DRV_OK)
  {
    FlightSystem_Init(&sys);

    PID_t *restored_rate_pids[3] = { &sys.rate_ctrl.p, &sys.rate_ctrl.q, &sys.rate_ctrl.r };
    PID_t *restored_angle_pids[3] = { &sys.angle_ctrl.roll, &sys.angle_ctrl.pitch, &sys.angle_ctrl.yaw };
    PID_t *restored_position_pids[3] = { &sys.position_ctrl.x, &sys.position_ctrl.y, &sys.position_ctrl.z };
    PID_t *restored_velocity_pids[3] = { &sys.velocity_ctrl.vx, &sys.velocity_ctrl.vy, &sys.velocity_ctrl.vz };

    for (uint8_t axis = 0U; axis < 3U; axis++)
    {
      restored_rate_pids[axis]->kp = retained_pid_rate[axis][0];
      restored_rate_pids[axis]->ki = retained_pid_rate[axis][1];
      restored_rate_pids[axis]->kd = retained_pid_rate[axis][2];
      restored_angle_pids[axis]->kp = retained_pid_angle[axis][0];
      restored_angle_pids[axis]->ki = retained_pid_angle[axis][1];
      restored_angle_pids[axis]->kd = retained_pid_angle[axis][2];
      restored_position_pids[axis]->kp = retained_pid_position[axis][0];
      restored_position_pids[axis]->ki = retained_pid_position[axis][1];
      restored_position_pids[axis]->kd = retained_pid_position[axis][2];
      restored_velocity_pids[axis]->kp = retained_pid_velocity[axis][0];
      restored_velocity_pids[axis]->ki = retained_pid_velocity[axis][1];
      restored_velocity_pids[axis]->kd = retained_pid_velocity[axis][2];
    }
  }

  FlightMode_ForceSafety((imu_status == DRV_OK) &&
                            (adc_status == HAL_OK));
  NRF24_BindControlSystem(&sys);
  (void)NRF24_ResetLink();

  __disable_irq();
  g_flag.system &= (FLAG_VL53CX_IRQ);
  __enable_irq();

  (void)HAL_TIM_Base_Start_IT(&htim6);
  IMU_TouchSampleTimer();
}

/* ============================================================
 *                          KHOI TAO
 * ============================================================ */
void App_PreInit(void)
{
  PWM_EarlySafe();
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  Scheduler_CaptureBootReason();
}

void App_Init(void)
{
  PWM_Init();
  (void)IMU_Init();
  (void)IMU_CalibAccel(&sys.sensor.imu);
  (void)TOF_Init();
  Receiver_Init(&g_receiver, &huart5);
  Battery_Init();
  (void)NRF24_Init();
  (void)GPS_Init(&huart1);
  NRF24_BindControlSystem(&sys);
  FlightSystem_Init(&sys);
  (void)TelemVars_ApplyDefaults();
  HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);
  HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 1, 0);
  HAL_TIM_Base_Start_IT(&htim6);
  IMU_TouchSampleTimer();
  Safety_StartWatchdog();
}

/* ============================================================
 *                       VONG LAP CHINH
 * ============================================================ */
void App_Loop(void)
{
  Safety_KickWatchdog();
  {
    SchedulerContext_t wd_ctx = { .sys = &sys };
    FaultWatchdog_Update(&wd_ctx);
  }
  __disable_irq();
  pending_flags |= g_flag.system;
  g_flag.system &= ~pending_flags;
  __enable_irq();

  if ((pending_flags & FLAG_SENSOR_RESET) != 0U)
  {
    pending_flags = 0U;
    reset_sensor_and_control_state();
    return;
  }

  if (pending_flags != 0U)
  {
    SchedulerContext_t sched_ctx = { .sys = &sys };
    Scheduler_RunTasks(&pending_flags, &sched_ctx);
  }
}
