#include "motor_port.h"
#include "motor_config.h"
#include "dual_motor_config.h"
#include "main.h"
#include "tim.h"
static uint8_t portReady;
static uint8_t port2Ready;
void MotorPort_GPIOInit(void)
{
  GPIO_InitTypeDef gpio = {0};
  __HAL_RCC_GPIOB_CLK_ENABLE();
  /* Direct, active-low EN: preload HIGH before enabling the output driver.
   * Reset/high-impedance safety still requires verified external hardware. */
  MotorPort_Enable(0U);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
  gpio.Pin = GPIO_PIN_0 | GPIO_PIN_10;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &gpio);
  gpio.Pin = GPIO_PIN_1;
#if MOTOR_HW_VERIFIED || MOTOR_DEBUG_MODE
  /* EN is OFF. Keep brake RELEASED while an unknown rotor may coast after
   * MCU reset; applying brake requires independent stop confirmation. */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, MOTOR_BRK_ACTIVE_GPIO ? GPIO_PIN_RESET : GPIO_PIN_SET);
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
#else
  /* NORMAL 未验证时保持输入；DEBUG 已按用户确认的直连极性控制。 */
  gpio.Mode = GPIO_MODE_INPUT;
#endif
  HAL_GPIO_Init(GPIOB, &gpio);
  portReady = 1U;
}
uint8_t MotorPort_Healthy(void)
{
  uint8_t healthy = (uint8_t)(portReady &&
      ((GPIOB->CRL & 0xFU) == 2U) &&
      (((GPIOB->CRH >> 8U) & 0xFU) == 2U));
#if MOTOR_HW_VERIFIED || MOTOR_DEBUG_MODE
  healthy = (uint8_t)(healthy && (((GPIOB->CRL >> 4U) & 0xFU) == 2U));
#endif
  return healthy;
}
uint8_t MotorPort_HardwareVerified(void) { return MOTOR_HW_VERIFIED; }
void MotorPort_Enable(uint8_t enabled)
{
  /* DEBUG 允许明确人工请求；NORMAL 的硬件锁保持独立。 */
  GPIO_PinState level = (GPIO_PinState)(((MOTOR_HW_VERIFIED || MOTOR_DEBUG_MODE) && enabled) ?
      MOTOR_EN_ACTIVE_GPIO : !MOTOR_EN_ACTIVE_GPIO);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, level);
}
void MotorPort_Brake(uint8_t brake)
{
#if MOTOR_HW_VERIFIED || MOTOR_DEBUG_MODE
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1,
      ((brake ? MOTOR_BRK_ACTIVE_GPIO : !MOTOR_BRK_ACTIVE_GPIO) != 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
#else
  (void)brake;
#endif
}
void MotorPort_Direction(uint8_t reverse)
{
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0,
      ((MOTOR_HW_VERIFIED || MOTOR_DEBUG_MODE) && reverse) ?
      (GPIO_PinState)MOTOR_FR_REVERSE_GPIO : (GPIO_PinState)!MOTOR_FR_REVERSE_GPIO);
}
uint8_t MotorPort_EnableLatch(void)
{ return (uint8_t)((GPIOB->ODR & GPIO_PIN_10) != 0U); }
uint8_t MotorPort_BrakeLatch(void)
{ return (uint8_t)((GPIOB->ODR & GPIO_PIN_1) != 0U); }
uint8_t MotorPort_BrakeIsOutput(void)
{ return (uint8_t)(((GPIOB->CRL >> 4U) & 0xFU) == 2U); }
void MotorPort_PWM(uint8_t duty)
{
  if (htim3.Instance != TIM3) { return; } /* early initialization fault */
  {
  uint32_t periodCounts = __HAL_TIM_GET_AUTORELOAD(&htim3) + 1U;
  /* Original tested PWM relationship, deliberately unchanged. */
  uint32_t compare = ((periodCounts * duty) + 50U) / 100U;
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, compare);
  }
}
void MotorPort2_GPIOInit(void)
{
  GPIO_InitTypeDef gpio = {0};
  __HAL_RCC_GPIOB_CLK_ENABLE();
  /* 先锁存安全电平，再切换为推挽输出，避免复位期间短暂使能。 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12,
      DUAL_M2_REVERSE ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13,
      MOTOR_BRK_ACTIVE_GPIO ? GPIO_PIN_RESET : GPIO_PIN_SET);
  gpio.Pin = GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &gpio);
  port2Ready = 1U;
}
uint8_t MotorPort2_Healthy(void)
{
  return (uint8_t)(port2Ready &&
      (((GPIOB->CRH >> 12U) & 0xFU) == 2U) &&
      (((GPIOB->CRH >> 16U) & 0xFU) == 2U) &&
      (((GPIOB->CRH >> 20U) & 0xFU) == 2U));
}
void MotorPort2_Enable(uint8_t enabled)
{
  GPIO_PinState level = (GPIO_PinState)(
      (((DUAL_MOTOR2_HW_VERIFIED && MOTOR_HW_VERIFIED) || MOTOR_DEBUG_MODE) && enabled) ?
      MOTOR_EN_ACTIVE_GPIO : !MOTOR_EN_ACTIVE_GPIO);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, level);
}
void MotorPort2_Brake(uint8_t brake)
{
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13,
      ((brake ? MOTOR_BRK_ACTIVE_GPIO : !MOTOR_BRK_ACTIVE_GPIO) != 0) ?
      GPIO_PIN_SET : GPIO_PIN_RESET);
}
void MotorPort2_Direction(uint8_t reverse)
{
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12,
      reverse ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
uint8_t MotorPort2_EnableLatch(void)
{ return (uint8_t)((GPIOB->ODR & GPIO_PIN_11) != 0U); }
uint8_t MotorPort2_BrakeLatch(void)
{ return (uint8_t)((GPIOB->ODR & GPIO_PIN_13) != 0U); }
uint8_t MotorPort2_DirectionLatch(void)
{ return (uint8_t)((GPIOB->ODR & GPIO_PIN_12) != 0U); }
uint8_t MotorPort_DirectionLatch(void)
{ return (uint8_t)((GPIOB->ODR & GPIO_PIN_0) != 0U); }
uint8_t MotorPort_PWMHealthy(void)
{
  return (uint8_t)(htim3.Instance == TIM3 && TIM3->PSC == 71U &&
      TIM3->ARR == 999U && (TIM3->CR1 & TIM_CR1_CEN) &&
      (TIM3->CCER & TIM_CCER_CC1E));
}
uint8_t MotorPort2_PWMHealthy(void)
{
  return (uint8_t)(MotorPort_PWMHealthy() && (TIM3->CCER & TIM_CCER_CC2E));
}
__weak uint8_t MotorPort2_IndependentStop(void) { return 0U; }
void MotorPort2_PWM(uint8_t duty)
{
  uint32_t periodCounts;
  uint32_t compare;
  if (htim3.Instance != TIM3) { return; }
  periodCounts = __HAL_TIM_GET_AUTORELOAD(&htim3) + 1U;
  compare = ((periodCounts * duty) + 50U) / 100U;
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, compare);
}
void MotorPort2_PWMCommit(void)
{
  if (htim3.Instance == TIM3) { TIM3->EGR = TIM_EGR_UG; }
}
uint32_t MotorPort_Millis(void) { return HAL_GetTick(); }
void MotorPort_PWMCommit(void)
{
  /* DEBUG 使能前立即装载 CCR 预装载值，避免短暂沿用波形测试占空比。 */
  if (htim3.Instance == TIM3) { TIM3->EGR = TIM_EGR_UG; }
}
__weak uint8_t MotorPort_IndependentStop(void) { return 0U; }
void Motor_EmergencyOff(void)
{
  /* Also callable before peripheral initialization, and in fatal handlers.
   * Do not apply an unverified high-speed brake. */
  __HAL_RCC_GPIOB_CLK_ENABLE();
  MotorPort_Enable(0U);
  MotorPort2_Enable(0U);
  if (htim3.Instance == TIM3) { MotorPort_PWM(100U); }
  if (htim3.Instance == TIM3) { MotorPort2_PWM(100U); }
}
