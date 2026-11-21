/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "fmpi2c.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "string.h"
#include "controller_scheduler.h"
#include "controller_scheduler_tasks.h"
#include "controller_main.h"
#include "IMU/imu.h"
#include "IMU/accel_offset.h"
#include "PWM/PWM.h"
#include "RF24/rf24.h"
#include "TOF/tof.h"
#include "TOF/custom_ranging_sensor.h"
#include "Battery/battery.h"
#include "Receiver/receiver.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */
/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */


/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
int _write(int file, char *ptr, int len);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
ControlSystem_t sys = {0} ;

static float retained_pid_rate[3][3];
static float retained_pid_angle[3][3];
static float retained_pid_position[3][3];
static float retained_pid_velocity[3][3];

static void reset_sensor_and_control_state(void)
{
  HAL_StatusTypeDef imu_status;
  HAL_StatusTypeDef adc_status;
  int32_t tof_status = BSP_ERROR_NONE;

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

  Scheduler_ForceSafetyMode(0U);
  ESC_Force(&sys.signals.u_esc);
  ESC_Output(&sys.signals.u_esc);
  /* Tang bo dem reset + chot nguon (PC / USER button) -> PC thay qua telemetry */
  Scheduler_CommitSensorReset();

  if (HAL_TIM_Base_Stop_IT(&htim6) != HAL_OK)
  {
    printf("[RESET] Failed to stop scheduler timer\r\n");
    return;
  }
  memset(&sys, 0, sizeof(sys));
  /* Bat PC gui lai offset accel sau reset, truoc khi cho phep FLIGHT */
  AccelOffset_Invalidate();
  ESC_Force(&sys.signals.u_esc);
  ESC_Output(&sys.signals.u_esc);

  imu_status = IMU_Reinitialize(&sys.sensor.imu);
  adc_status = ADC_Reinitialize();

  rpm_last_capture = HAL_GetTick();
  if (imu_status == HAL_OK)
  {
    Controller_Init(&sys);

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

  /* ToF is not required by the flight-control loops; it must not block re-arming. */
  Scheduler_ForceSafetyMode((imu_status == HAL_OK) &&
                            (adc_status == HAL_OK));
  NRF24_BindControlSystem(&sys);
  /* Lenh reset den qua ACK payload giua burst TX: don sach nRF24 de telemetry
   * chay lai ngay (khong thi chan IRQ ket LOW, mat telemetry). */
  NRF24_ResetLink();

  if (imu_status != HAL_OK)
    printf("[RESET] IMU reinitialization failed: %d\r\n", (int)imu_status);
  if (adc_status != HAL_OK)
    printf("[RESET] ADC reinitialization failed: %d\r\n", (int)adc_status);
  if (tof_status != BSP_ERROR_NONE)
    printf("[RESET] ToF reinitialization failed: %ld\r\n", (long)tof_status);

  __disable_irq();
  g_flag.system &= (FLAG_VL53CX_IRQ);
  __enable_irq();

  if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK)
  {
    printf("[RESET] Failed to restart scheduler timer\r\n");
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

/* Enable DWT cycle counter for scheduler delay monitoring. */
CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
DWT->CYCCNT = 0U;
DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  Scheduler_CaptureBootReason();   /* nguon / nut RESET / software / watchdog */
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM2_Init();
  MX_TIM5_Init();
  MX_I2C3_Init();
  MX_SPI1_Init();
  MX_TIM6_Init();
  MX_TIM8_Init();
  MX_USART2_UART_Init();
  MX_FMPI2C1_Init();
  MX_UART5_Init();
  /* USER CODE BEGIN 2 */
  /* receiver and rpm_last_capture are now module-level globals */
  PWM_Init();   /* Xuat 1000us cho ESC ngay lap tuc, truoc khi calib IMU (mat thoi gian) */
  IMU_Init();
  Calib_Accel(&sys.sensor.imu);
  if (tof_enabled)
  {
    TOF_Init();
  }
  Receiver_Init(&g_receiver, &huart5);
  ADC_Init();
  NRF24_Init();
  NRF24_BindControlSystem(&sys);
  Controller_Init(&sys);
  HAL_TIM_Base_Start_IT(&htim6);   // 0.625ms system tick
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */


  while (1) {
    static uint32_t pending_flags = 0U;
    __disable_irq();
    pending_flags |= g_flag.system;
    g_flag.system &= ~pending_flags;
    __enable_irq();

    if ((pending_flags & FLAG_SENSOR_RESET) != 0U)
    {
      pending_flags = 0U;
      reset_sensor_and_control_state();
      continue;
    }

    if (pending_flags != 0U)
    {
      SchedulerContext_t sched_ctx = { .sys = &sys };
      Scheduler_RunTasks(&pending_flags, &sched_ctx);
    }
  }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  

  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* Non-blocking UART2 logger: printf enqueues bytes, DMA sends in background. */
#define UART2_LOG_TX_BUFFER_SIZE 4096U

static uint8_t uart2_log_tx_buf[UART2_LOG_TX_BUFFER_SIZE];
static volatile uint16_t uart2_log_tx_head = 0U;
static volatile uint16_t uart2_log_tx_tail = 0U;
static volatile uint16_t uart2_log_dma_len = 0U;
static volatile uint8_t uart2_log_dma_busy = 0U;

static void UART2_LogKickDma(void)
{
  uint16_t tail;
  uint16_t head;
  uint16_t len;

  __disable_irq();
  if (uart2_log_dma_busy != 0U)
  {
    __enable_irq();
    return;
  }

  tail = uart2_log_tx_tail;
  head = uart2_log_tx_head;
  if (head == tail)
  {
    __enable_irq();
    return;
  }

  if (head > tail)
  {
    len = (uint16_t)(head - tail);
  }
  else
  {
    len = (uint16_t)(UART2_LOG_TX_BUFFER_SIZE - tail);
  }

  uart2_log_dma_len = len;
  uart2_log_dma_busy = 1U;
  __enable_irq();

  if (HAL_UART_Transmit_DMA(&huart2, &uart2_log_tx_buf[tail], len) != HAL_OK)
  {
    __disable_irq();
    uart2_log_dma_busy = 0U;
    uart2_log_dma_len = 0U;
    __enable_irq();
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    __disable_irq();
    uart2_log_tx_tail = (uint16_t)((uart2_log_tx_tail + uart2_log_dma_len) % UART2_LOG_TX_BUFFER_SIZE);
    uart2_log_dma_len = 0U;
    uart2_log_dma_busy = 0U;
    __enable_irq();

    UART2_LogKickDma();
  }
}

int _write(int file, char *ptr, int len)
{
  int written = 0;
  (void)file;

  if ((ptr == NULL) || (len <= 0))
  {
    return 0;
  }

  __disable_irq();
  while (written < len)
  {
    uint16_t next = (uint16_t)((uart2_log_tx_head + 1U) % UART2_LOG_TX_BUFFER_SIZE);
    if (next == uart2_log_tx_tail)
    {
      break;
    }

    uart2_log_tx_buf[uart2_log_tx_head] = (uint8_t)ptr[written];
    uart2_log_tx_head = next;
    written++;
  }
  __enable_irq();

  UART2_LogKickDma();

  return written;
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
