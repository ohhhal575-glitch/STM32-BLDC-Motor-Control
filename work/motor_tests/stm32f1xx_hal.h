#ifndef TEST_HAL_H
#define TEST_HAL_H
#include <stdint.h>
#include <stddef.h>
typedef struct { uint32_t SR, CNT, CCR1, CCR2, ARR, DIER, EGR, PSC, CR1, CCER; } TIM_TypeDef;
#define TIM_CR1_CEN 1U
#define TIM_CCER_CC1E 1U
#define TIM_CCER_CC2E 16U
#define TIM_EGR_UG 1U
typedef struct { TIM_TypeDef *Instance; uint32_t Channel; } TIM_HandleTypeDef;
typedef enum { HAL_OK = 0, HAL_ERROR = 1 } HAL_StatusTypeDef;
extern TIM_TypeDef mockTim2, mockTim3, mockTim4;
#define TIM2 (&mockTim2)
#define TIM3 (&mockTim3)
#define TIM4 (&mockTim4)
#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_2 1U
#define HAL_TIM_ACTIVE_CHANNEL_1 1U
#define HAL_TIM_ACTIVE_CHANNEL_CLEARED 0U
#define TIM_FLAG_UPDATE 1U
#define TIM_FLAG_CC1 2U
#define TIM_FLAG_CC1OF 512U
#define TIM_IT_UPDATE TIM_FLAG_UPDATE
#define TIM_IT_CC1 TIM_FLAG_CC1
extern uint32_t mockMs, mockPrimask, injectWrapOnCounter, injectWrapOnCapture;
uint32_t mockCounter(TIM_HandleTypeDef *timer);
uint32_t HAL_TIM_ReadCapturedValue(TIM_HandleTypeDef *timer, uint32_t channel);
HAL_StatusTypeDef HAL_TIM_IC_Start_IT(TIM_HandleTypeDef *timer, uint32_t channel);
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *timer);
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *timer);
#define __HAL_TIM_GET_AUTORELOAD(h) ((h)->Instance->ARR)
#define __HAL_TIM_GET_COUNTER(h) mockCounter(h)
#define __HAL_TIM_SET_COUNTER(h,v) ((h)->Instance->CNT = (v))
#define __HAL_TIM_SET_COMPARE(h,c,v) ((c)==TIM_CHANNEL_2 ? ((h)->Instance->CCR2=(v)) : ((h)->Instance->CCR1=(v)))
#define __HAL_TIM_CLEAR_FLAG(h,f) ((h)->Instance->SR &= ~(f))
#define __HAL_TIM_ENABLE_IT(h,f) ((h)->Instance->DIER |= (f))
#define __get_PRIMASK() mockPrimask
#define __disable_irq() (mockPrimask = 1U)
void mockRestorePrimask(uint32_t value);
#define __set_PRIMASK(v) mockRestorePrimask(v)
#define HAL_GetTick() mockMs
typedef struct { uint32_t CRL, CRH, ODR; } GPIO_TypeDef;
extern GPIO_TypeDef mockGPIOB;
#define GPIOB (&mockGPIOB)
#define GPIO_PIN_0 1U
#define GPIO_PIN_1 2U
#define GPIO_PIN_10 1024U
#define GPIO_PIN_11 2048U
#define GPIO_PIN_12 4096U
#define GPIO_PIN_13 8192U
#define GPIO_MODE_OUTPUT_PP 2U
#define GPIO_MODE_INPUT 4U
#define GPIO_NOPULL 0U
#define GPIO_SPEED_FREQ_LOW 2U
typedef struct { uint32_t Pin, Mode, Pull, Speed; } GPIO_InitTypeDef;
typedef enum {GPIO_PIN_RESET=0, GPIO_PIN_SET=1} GPIO_PinState;
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState value);
#define __HAL_RCC_GPIOB_CLK_ENABLE() ((void)0)
#define __weak __attribute__((weak))
#endif
