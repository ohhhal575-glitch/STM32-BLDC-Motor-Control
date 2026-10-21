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
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "speed_capture.h"
#include "motor_speed.h"
#include "motor_control.h"
#include "motor_port.h"
#include "motor_protocol.h"
#include "motor_pid.h"
#include "dual_motor.h"
#include "usbd_cdc_if.h"
#include <stdio.h>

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
static volatile SpeedCaptureState speedState;
static volatile SpeedCaptureState speedState2;
static uint64_t speedEpochTicks = 0U;
static uint64_t speed2EpochTicks = 0U;
static uint64_t speedIrqTimestamp = 0U;
static uint64_t speed2IrqTimestamp = 0U;
static uint32_t speedTimerPeriod = 65536U;
static uint32_t speed2TimerPeriod = 65536U;
static uint32_t speedReportMs = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void Speed_Start(void);
static void Speed_Report(void);
static void Speed_Service(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM3_Init();
  MX_USB_DEVICE_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */
MotorSpeed_Init();
  Motor_Init();
  DualMotor_Init();
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK) {
    Motor_RaiseFault(MOTOR_FAULT_TIMER);
  }
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2) != HAL_OK) {
    Motor_RaiseFault(MOTOR_FAULT_TIMER);
  }
  Speed_Start();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    Speed_Service();
    Motor_Service(CDC_IsConnected_FS());
    DualMotor_Service(CDC_IsConnected_FS());
    CDC_ServiceRx_FS();
    MotorPid_Service(CDC_IsConnected_FS());
    DualMotor_Service(CDC_IsConnected_FS());
    Speed_Report();
    CDC_ServiceTx_FS();
  }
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
static void Speed_Start(void)
{
  uint32_t primask;
  HAL_StatusTypeDef status;

  primask = __get_PRIMASK();
  __disable_irq();
  Speed_Reset(&speedState);
  Speed_Reset(&speedState2);
  speedEpochTicks = 0U;
  speed2EpochTicks = 0U;
  speedTimerPeriod = __HAL_TIM_GET_AUTORELOAD(&htim2) + 1U;
  speed2TimerPeriod = __HAL_TIM_GET_AUTORELOAD(&htim4) + 1U;
  __HAL_TIM_SET_COUNTER(&htim2, 0U);
  __HAL_TIM_SET_COUNTER(&htim4, 0U);
  /* Discard the update flag left by initialization before enabling UIE. */
  __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE | TIM_FLAG_CC1 | TIM_FLAG_CC1OF);
  __HAL_TIM_ENABLE_IT(&htim2, TIM_IT_UPDATE);
  status = HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_1);
  if (status == HAL_OK)
  {
    __HAL_TIM_CLEAR_FLAG(&htim4, TIM_FLAG_UPDATE | TIM_FLAG_CC1 | TIM_FLAG_CC1OF);
    __HAL_TIM_ENABLE_IT(&htim4, TIM_IT_UPDATE);
    status = HAL_TIM_IC_Start_IT(&htim4, TIM_CHANNEL_1);
  }
  __set_PRIMASK(primask);
  if (status != HAL_OK)
  {
    Motor_RaiseFault(MOTOR_FAULT_TIMER);
  }
  speedReportMs = HAL_GetTick();
}

void Speed_TIM4_IRQHandler(void)
{
  uint32_t flags;
  uint32_t flagsBefore;
  uint32_t flagsAfter;
  uint32_t captured;
  uint32_t counter;
  uint32_t overcapture;
  uint32_t haveCapture;

  flags = TIM4->SR;
  haveCapture = flags & TIM_FLAG_CC1;
  captured = 0U;
  if (haveCapture != 0U)
  {
    captured = HAL_TIM_ReadCapturedValue(&htim4, TIM_CHANNEL_1);
  }
  flagsBefore = TIM4->SR;
  counter = __HAL_TIM_GET_COUNTER(&htim4);
  flagsAfter = TIM4->SR;
  if (((flagsBefore ^ flagsAfter) & TIM_FLAG_UPDATE) != 0U)
  {
    counter = __HAL_TIM_GET_COUNTER(&htim4);
  }
  overcapture = (flags | flagsBefore | flagsAfter) & TIM_FLAG_CC1OF;
  if ((flagsAfter & TIM_FLAG_UPDATE) != 0U)
  {
    __HAL_TIM_CLEAR_FLAG(&htim4, TIM_FLAG_UPDATE);
    HAL_TIM_PeriodElapsedCallback(&htim4);
  }
  if (overcapture != 0U)
  {
    __HAL_TIM_CLEAR_FLAG(&htim4, TIM_FLAG_CC1OF);
    Speed_Invalidate(&speedState2);
  }
  else if (haveCapture != 0U)
  {
    speed2IrqTimestamp = Speed_ExtendCapture(speed2EpochTicks, speed2TimerPeriod,
                                            captured, counter);
    htim4.Channel = HAL_TIM_ACTIVE_CHANNEL_1;
    HAL_TIM_IC_CaptureCallback(&htim4);
    htim4.Channel = HAL_TIM_ACTIVE_CHANNEL_CLEARED;
  }
}

void Speed_TIM2_IRQHandler(void)
{
  uint32_t flags;
  uint32_t flagsBefore;
  uint32_t flagsAfter;
  uint32_t captured;
  uint32_t counter;
  uint32_t overcapture;
  uint32_t haveCapture;

  flags = TIM2->SR;
  haveCapture = flags & TIM_FLAG_CC1;
  captured = 0U;
  if (haveCapture != 0U)
  {
    /* In input mode, reading CCR1 clears CC1IF. Do not clear it again:
     * an edge arriving after this read belongs to the next interrupt. */
    captured = HAL_TIM_ReadCapturedValue(&htim2, TIM_CHANNEL_1);
  }
  flagsBefore = TIM2->SR;
  counter = __HAL_TIM_GET_COUNTER(&htim2);
  flagsAfter = TIM2->SR;
  if (((flagsBefore ^ flagsAfter) & TIM_FLAG_UPDATE) != 0U)
  {
    /* Overflow occurred during the snapshot; CNT must be read again. */
    counter = __HAL_TIM_GET_COUNTER(&htim2);
  }
  overcapture = (flags | flagsBefore | flagsAfter) & TIM_FLAG_CC1OF;
  if ((flagsAfter & TIM_FLAG_UPDATE) != 0U)
  {
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);
    HAL_TIM_PeriodElapsedCallback(&htim2);
  }
  if (overcapture != 0U)
  {
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_CC1OF);
    Speed_Invalidate(&speedState);
  }
  else if (haveCapture != 0U)
  {
    speedIrqTimestamp = Speed_ExtendCapture(speedEpochTicks, speedTimerPeriod,
                                           captured, counter);
    htim2.Channel = HAL_TIM_ACTIVE_CHANNEL_1;
    HAL_TIM_IC_CaptureCallback(&htim2);
    htim2.Channel = HAL_TIM_ACTIVE_CHANNEL_CLEARED;
  }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM2)
  {
    speedEpochTicks += speedTimerPeriod;
  }
  else if (htim->Instance == TIM4)
  {
    speed2EpochTicks += speed2TimerPeriod;
  }
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  if ((htim->Instance == TIM2) &&
      (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1))
  {
    Speed_OnEdge(&speedState, speedIrqTimestamp, HAL_GetTick());
  }
  else if ((htim->Instance == TIM4) &&
           (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1))
  {
    Speed_OnEdge(&speedState2, speed2IrqTimestamp, HAL_GetTick());
  }
}

static void Speed_Service(void)
{
  SpeedCaptureState snapshot;
  SpeedCaptureState snapshot2;
  uint32_t nowMs, primask = __get_PRIMASK();
  __disable_irq();
  nowMs = HAL_GetTick();
  Speed_CheckTimeout(&speedState, nowMs);
  Speed_CheckTimeout(&speedState2, nowMs);
  snapshot = speedState;
  snapshot2 = speedState2;
  __set_PRIMASK(primask);
  MotorSpeed_Update(&snapshot, nowMs);
  MotorSpeed_UpdateChannel(1U, &snapshot2, nowMs);
}
static void Speed_Report(void)
{
  static MotorState lastState = MOTOR_DISABLED;
  static MotorFault lastFault = MOTOR_NO_FAULT;
  static DualSystemState lastDualState = DUAL_SYSTEM_IDLE;
  static DualFaultCode lastDualFault = DUAL_FAULT_NONE;
  static char message[MOTOR_STATUS_CAPACITY];
  uint16_t length;
  uint32_t nowMs = HAL_GetTick();
  const MotorData *m = Motor_GetData();
  const DualMotorData *d = DualMotor_Get();
  if (((uint32_t)(nowMs-speedReportMs) < SPEED_REPORT_MS) &&
      (lastState == m->state) && (lastFault == m->fault) &&
      (lastDualState == d->state) && (lastDualFault == d->faultCode)) { return; }
  lastState = m->state;
  lastFault = m->fault;
  lastDualState = d->state;
  lastDualFault = d->faultCode;
  speedReportMs = nowMs;
  length = Motor_FormatStatus(message, sizeof(message), 0U);
  if (length) { (void)CDC_QueueSpeed_FS((const uint8_t *)message, length); }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  Motor_EmergencyOff(); /* hardware gate off before fatal halt */
  Motor_RaiseFault(MOTOR_FAULT_INIT);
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
