#ifndef TEST_HAL_H
#define TEST_HAL_H
#include <stdint.h>
#include <stddef.h>
typedef struct { uint32_t SR, CNT, CCR1, ARR, DIER; } TIM_TypeDef;
typedef struct { TIM_TypeDef *Instance; uint32_t Channel; } TIM_HandleTypeDef;
typedef enum { HAL_OK = 0, HAL_ERROR = 1 } HAL_StatusTypeDef;
extern TIM_TypeDef mockTim2, mockTim3;
#define TIM2 (&mockTim2)
#define TIM3 (&mockTim3)
#define TIM_CHANNEL_1 0U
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
#define __HAL_TIM_SET_COMPARE(h,c,v) ((h)->Instance->CCR1 = (v))
#define __HAL_TIM_CLEAR_FLAG(h,f) ((h)->Instance->SR &= ~(f))
#define __HAL_TIM_ENABLE_IT(h,f) ((h)->Instance->DIER |= (f))
#define __get_PRIMASK() mockPrimask
#define __disable_irq() (mockPrimask = 1U)
#define __set_PRIMASK(v) (mockPrimask = (v))
#define HAL_GetTick() mockMs
#endif
