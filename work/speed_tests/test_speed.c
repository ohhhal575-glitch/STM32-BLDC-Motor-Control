#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "tim.h"
#include "speed_capture.h"
#include "usbd_cdc_if.h"

TIM_TypeDef mockTim2, mockTim3;
TIM_HandleTypeDef htim2 = { &mockTim2, 0U };
TIM_HandleTypeDef htim3 = { &mockTim3, 0U };
uint32_t mockMs, mockPrimask, injectWrapOnCounter, injectWrapOnCapture;
static uint32_t startCount, rearmCount;
static USBD_CDC_HandleTypeDef mockCdc;
USBD_HandleTypeDef hUsbDeviceFS;

/* Actual user regions extracted from main.c by Run-Tests.ps1. */
#include "main_speed_under_test.inc"
#include "../../USB_DEVICE/App/usbd_cdc_if.c"

void Error_Handler(void) { assert(0); }
uint32_t mockCounter(TIM_HandleTypeDef *h)
{
  uint32_t result = h->Instance->CNT;
  if (injectWrapOnCounter != 0U) {
    h->Instance->CNT = 0U;
    h->Instance->SR |= TIM_FLAG_UPDATE;
    injectWrapOnCounter = 0U;
  }
  return result;
}
uint32_t HAL_TIM_ReadCapturedValue(TIM_HandleTypeDef *h, uint32_t channel)
{
  uint32_t result = h->Instance->CCR1;
  (void)channel;
  h->Instance->SR &= ~TIM_FLAG_CC1;
  if (injectWrapOnCapture != 0U) {
    h->Instance->CNT = 3U;
    h->Instance->SR |= TIM_FLAG_UPDATE;
    injectWrapOnCapture = 0U;
  }
  return result;
}
HAL_StatusTypeDef HAL_TIM_IC_Start_IT(TIM_HandleTypeDef *h, uint32_t channel)
{
  (void)channel;
  h->Instance->DIER |= TIM_IT_CC1;
  startCount++;
  return HAL_OK;
}
uint8_t USBD_CDC_SetTxBuffer(USBD_HandleTypeDef *d, uint8_t *b, uint16_t n)
{
  USBD_CDC_HandleTypeDef *c = d->pClassData;
  c->TxBuffer = b; c->TxLength = n; return USBD_OK;
}
uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *d, uint8_t *b)
{ (void)d; (void)b; return USBD_OK; }
uint8_t USBD_CDC_TransmitPacket(USBD_HandleTypeDef *d)
{
  USBD_CDC_HandleTypeDef *c = d->pClassData;
  assert(c->TxState == 0U); c->TxState = 1U; return USBD_OK;
}
uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *d)
{ (void)d; rearmCount++; return USBD_OK; }

static void resetAll(void)
{
  memset(&mockTim2, 0, sizeof(mockTim2));
  memset(&mockTim3, 0, sizeof(mockTim3));
  memset(&mockCdc, 0, sizeof(mockCdc));
  mockTim2.ARR = 65535U; mockTim3.ARR = 999U;
  mockMs = 0U; mockPrimask = 0U;
  injectWrapOnCapture = 0U; injectWrapOnCounter = 0U;
  hUsbDeviceFS.pClassData = &mockCdc;
  hUsbDeviceFS.dev_state = USBD_STATE_CONFIGURED;
  CDC_Init_FS(); Speed_Start();
  assert(mockPrimask == 0U);
  assert((mockTim2.DIER & (TIM_IT_UPDATE | TIM_IT_CC1)) == 3U);
}
static void edge(uint64_t absoluteTicks)
{
  while ((speedEpochTicks + 65536U) <= absoluteTicks) {
    mockTim2.SR = TIM_FLAG_UPDATE;
    mockTim2.CNT = 0U;
    Speed_TIM2_IRQHandler();
  }
  mockMs = (uint32_t)(absoluteTicks / 1000U);
  mockTim2.CCR1 = (uint32_t)(absoluteTicks % 65536U);
  mockTim2.CNT = mockTim2.CCR1;
  mockTim2.SR = TIM_FLAG_CC1;
  Speed_TIM2_IRQHandler();
}
static uint32_t frequency(void)
{
  SpeedCaptureState copy = speedState;
  return Speed_FrequencyCentiHz(&copy, mockMs);
}
static void receive(const char *message)
{
  uint32_t n = (uint32_t)strlen(message);
  memcpy(UserRxBufferFS, message, n);
  CDC_Receive_FS(UserRxBufferFS, &n);
}
static void testFrequency(void)
{
  uint32_t hz;
  const uint32_t inputs[3] = {100U,500U,1000U};
  unsigned int i;
  for (i = 0; i < 3; i++) {
    resetAll(); hz = inputs[i];
    edge(100U); assert(frequency() == 0U);
    edge(100U + 1000000U / hz); assert(frequency() == hz * 100U);
  }
  puts("PASS: first edge and 100/500/1000 Hz");
  resetAll(); edge(65000U); edge(75000U);
  assert(frequency() == 10000U);
  resetAll(); edge(65000U); edge(365000U);
  assert(frequency() == 333U);
  assert(speedState.periodTicks == 300000U);
  puts("PASS: one wrap and multiple wraps (300000 ticks -> 3.33 Hz)");
  mockMs = speedState.lastPulseMs + SPEED_TIMEOUT_MS - 1U;
  assert(frequency() == 333U);
  mockMs++; assert(frequency() == 0U);
  edge(2365000U); assert(frequency() == 0U);
  edge(2375000U); assert(frequency() == 10000U);
  puts("PASS: exact timeout boundary and restart requires two edges");
  resetAll(); edge(0U); edge(99U); assert(frequency() == 0U);
  edge(99U); assert(frequency() == 0U);
  resetAll(); edge(0U); edge(100U); assert(frequency() == 1000000U);
  puts("PASS: duplicate timestamp, invalid fast period and 10 kHz limit");
  resetAll();
  Speed_OnEdge(&speedState, 100U, 0xfffffff0U);
  Speed_OnEdge(&speedState, 10100U, 0xfffffffaU);
  mockMs = 20U; assert(frequency() == 10000U);
  mockMs = 994U; assert(frequency() == 0U);
  puts("PASS: millisecond tick wrap");
  resetAll();
  speedEpochTicks = ((uint64_t)1U << 32);
  edge(((uint64_t)1U << 32) + 65000U);
  edge(((uint64_t)1U << 32) + 75000U);
  assert(frequency() == 10000U);
  puts("PASS: extended timestamp beyond 32-bit range");
}
static void testRaces(void)
{
  resetAll(); edge(60000U);
  mockTim2.CCR1 = 65000U; mockTim2.CNT = 10U;
  mockTim2.SR = TIM_FLAG_CC1 | TIM_FLAG_UPDATE;
  Speed_TIM2_IRQHandler();
  assert(speedState.lastTicks == 65000U);
  assert(speedState.periodTicks == 5000U);
  assert(speedEpochTicks == 65536U);
  resetAll(); edge(65000U);
  mockTim2.CCR1 = 10U; mockTim2.CNT = 20U;
  mockTim2.SR = TIM_FLAG_CC1 | TIM_FLAG_UPDATE;
  Speed_TIM2_IRQHandler();
  assert(speedState.lastTicks == 65546U);
  assert(speedState.periodTicks == 546U);
  puts("PASS: simultaneous capture/update on both sides of overflow");
  resetAll(); edge(65000U);
  mockTim2.CCR1 = 0U; mockTim2.CNT = 0U;
  mockTim2.SR = TIM_FLAG_CC1 | TIM_FLAG_UPDATE;
  Speed_TIM2_IRQHandler();
  assert(speedState.lastTicks == 65536U);
  assert(speedState.periodTicks == 536U);
  puts("PASS: capture exactly at overflow (CCR1 == CNT == 0)");
  resetAll(); edge(60000U);
  mockTim2.CCR1 = 65000U; mockTim2.CNT = 65535U;
  mockTim2.SR = TIM_FLAG_CC1; injectWrapOnCounter = 1U;
  Speed_TIM2_IRQHandler();
  assert(speedState.lastTicks == 65000U);
  assert(speedEpochTicks == 65536U);
  resetAll(); edge(60000U);
  mockTim2.CCR1 = 65000U; mockTim2.CNT = 65535U;
  mockTim2.SR = TIM_FLAG_CC1; injectWrapOnCapture = 1U;
  Speed_TIM2_IRQHandler();
  assert(speedState.lastTicks == 65000U);
  assert(speedEpochTicks == 65536U);
  puts("PASS: overflow during CCR/CNT/SR snapshot");
  mockTim2.CCR1 = 20U; mockTim2.CNT = 30U;
  mockTim2.SR = TIM_FLAG_CC1 | TIM_FLAG_CC1OF;
  Speed_TIM2_IRQHandler(); assert(speedState.haveEdge == 0U);
  assert(frequency() == 0U);
  puts("PASS: overcapture invalidates measurement");
}
static void testUsb(void)
{
  uint8_t saved[64];
  uint8_t owned[] = "owned";
  uint32_t n, i;
  resetAll(); edge(100U); edge(10100U);
  mockMs = 500U; Speed_Report(); CDC_ServiceTx_FS();
  assert(mockCdc.TxLength == strlen("SPEED_FREQ=100.00 Hz\r\n"));
  assert(memcmp(mockCdc.TxBuffer,"SPEED_FREQ=100.00 Hz\r\n",mockCdc.TxLength) == 0);
  memcpy(saved, mockCdc.TxBuffer, mockCdc.TxLength);
  receive("PWM=25\r\nhello\r\n");
  assert(mockTim3.CCR1 == 250U);
  mockMs = 1500U; Speed_Report(); CDC_ServiceTx_FS();
  assert(speedState.haveEdge == 0U);
  assert(memcmp(saved, mockCdc.TxBuffer, mockCdc.TxLength) == 0);
  assert(mockPrimask == 0U);
  mockCdc.TxState = 0U; CDC_ServiceTx_FS();
  assert(memcmp(mockCdc.TxBuffer,"PWM=25\r\nhello\r\n",15U) == 0);
  mockCdc.TxState = 0U; CDC_ServiceTx_FS();
  assert(memcmp(mockCdc.TxBuffer,"SPEED_FREQ=0.00 Hz\r\n",20U) == 0);
  puts("PASS: 500 ms report, echo priority, BUSY immutability and stop format");
  mockCdc.TxState = 0U;
  assert(CDC_Transmit_FS(owned,5U) == USBD_OK);
  owned[0] = 'X'; assert(mockCdc.TxBuffer[0] == 'o');
  assert(CDC_Transmit_FS(owned,5U) == USBD_BUSY);
  mockPrimask = 1U;
  assert(CDC_Transmit_FS(owned,5U) == USBD_BUSY);
  assert(mockPrimask == 1U); mockPrimask = 0U;
  hUsbDeviceFS.pClassData = NULL;
  assert(CDC_Transmit_FS(owned,5U) == USBD_FAIL);
  CDC_ServiceTx_FS(); assert(mockPrimask == 0U);
  puts("PASS: TX owns copied memory, disconnected NULL-class handling");
  resetAll();
  receive("PW"); receive("M=75\r\nPWM=100\n");
  assert(mockTim3.CCR1 == 1000U);
  receive("PWM=0\r\n"); assert(mockTim3.CCR1 == 0U);
  receive("PWM=50\n"); assert(mockTim3.CCR1 == 500U);
  receive("PWM=101\nPWM=-1\nPWM=25.5\npwm=25\nPWM=25x\n");
  assert(mockTim3.CCR1 == 500U);
  receive("PWM=00000000000000000000000000000000000000000025\n");
  assert(mockTim3.CCR1 == 500U);
  receive("PWM=25\n"); assert(mockTim3.CCR1 == 250U);
  n = rearmCount;
  for (i = 0U; i < 300U; i++) { receive("PWM=75\n"); }
  assert(mockTim3.CCR1 == 750U);
  assert(rearmCount == n + 300U);
  assert(cdcEchoDroppedPackets > 0U);
  assert(cdcEchoCount <= CDC_ECHO_QUEUE_SIZE);
  puts("PASS: PWM regressions, split/coalesced RX, invalid/long lines, queue saturation");
  CDC_DeInit_FS(); assert(cdcEchoCount == 0U);
  assert(cdcSpeedLength == 0U);
  puts("PASS: deinitialization clears pending messages");
}
int main(void)
{
  testFrequency(); testRaces(); testUsb();
  assert(startCount > 0U);
  puts("ALL TESTS PASSED (real firmware functions, simulated HAL/USB registers)");
  return 0;
}
