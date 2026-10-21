#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "tim.h"
#include "speed_capture.h"
#include "usbd_cdc_if.h"
#include "motor_config.h"
#include "motor_control.h"
#include "motor_port.h"
#include "motor_speed.h"
#include "motor_protocol.h"
#include "dual_motor.h"

TIM_TypeDef mockTim2, mockTim3, mockTim4;
TIM_HandleTypeDef htim2 = { &mockTim2, 0U };
TIM_HandleTypeDef htim3 = { &mockTim3, 0U };
TIM_HandleTypeDef htim4 = { &mockTim4, 0U };
GPIO_TypeDef mockGPIOB;
static uint8_t independentStop, independentStop2, failGpio, failTimer;
uint32_t mockMs, mockPrimask, injectWrapOnCounter, injectWrapOnCapture;
static uint32_t startCount, rearmCount;
static uint64_t injectEdgeOnRestore;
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
  return failTimer ? HAL_ERROR : HAL_OK;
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
  memset(&mockTim4, 0, sizeof(mockTim4));
  memset(&mockCdc, 0, sizeof(mockCdc));
  mockTim2.ARR = 65535U; mockTim3.ARR = 999U; mockTim4.ARR = 65535U;
  mockTim3.PSC = 71U; mockTim3.CR1 = TIM_CR1_CEN;
  mockTim3.CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
  mockMs = 0U; mockPrimask = 0U;
  injectWrapOnCapture = 0U; injectWrapOnCounter = 0U; injectEdgeOnRestore = 0U;
  hUsbDeviceFS.pClassData = &mockCdc;
  hUsbDeviceFS.dev_state = USBD_STATE_CONFIGURED;
  independentStop=independentStop2=failGpio=failTimer=0U;
  memset(&mockGPIOB,0,sizeof(mockGPIOB));
  MotorPort_GPIOInit(); MotorSpeed_Init(); Motor_Init(); DualMotor_Init();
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
  Speed_Service();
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

uint8_t MotorPort_IndependentStop(void) { return independentStop; }
uint8_t MotorPort2_IndependentStop(void) { return independentStop2; }
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init)
{
  unsigned int bit;
  /* Inspect the latch BEFORE output mode becomes active; this is not voltage. */
  if ((init->Pin & GPIO_PIN_10) && init->Mode==GPIO_MODE_OUTPUT_PP) {
    assert(port->ODR & GPIO_PIN_10);
  }
#if MOTOR_DEBUG_MODE
  if ((init->Pin & GPIO_PIN_1) && init->Mode==GPIO_MODE_OUTPUT_PP) {
    assert(port->ODR & GPIO_PIN_1); /* released latch BEFORE output mode */
  }
#endif
  if (failGpio) { return; }
  for(bit=0;bit<16;bit++) {
    uint32_t *reg=bit<8 ? &port->CRL : &port->CRH;
    unsigned int shift=(bit%8)*4;
    if(init->Pin & (1U<<bit)) { *reg=(*reg & ~(15U<<shift)) | (init->Mode<<shift); }
  }
}
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState value)
{
#if MOTOR_DEBUG_MODE
  if ((pin & GPIO_PIN_10) && value==GPIO_PIN_RESET) {
    assert(mockTim3.EGR==TIM_EGR_UG);
    if (DualMotor_Get()->state != DUAL_SYSTEM_RUNNING) { assert(mockTim3.CCR1==1000U); }
    mockTim3.EGR=0U; /* emulate self-clearing UG; assert commit before EN */
  }
#endif
  if(value) { port->ODR |= pin; } else { port->ODR &= ~pin; }
}
void mockRestorePrimask(uint32_t value)
{
  mockPrimask=value;
  if (!value && injectEdgeOnRestore) {
    uint64_t timestamp=injectEdgeOnRestore;
    injectEdgeOnRestore=0;
    Speed_OnEdge(&speedState,timestamp,mockMs);
  }
}
static void service(uint32_t ms, uint8_t connected)
{
  mockMs=ms;
  hUsbDeviceFS.dev_state=connected ? USBD_STATE_CONFIGURED : 0U;
  Speed_Service(); Motor_Service(connected); DualMotor_Service(connected);
}
static char replies[20000];
static void drain(void)
{
  unsigned int limit=200;
  size_t used=0;
  replies[0]=0;
  while(limit--) {
    mockCdc.TxState=0;
    CDC_ServiceRx_FS(); CDC_ServiceTx_FS();
    if(mockCdc.TxState) {
      assert(used+mockCdc.TxLength<sizeof(replies));
      memcpy(replies+used,mockCdc.TxBuffer,mockCdc.TxLength);
      used+=mockCdc.TxLength; replies[used]=0;
    }
    if(!cdcRxCount && !cdcEchoCount && !cdcSpeedLength) break;
  }
  assert(limit>0);
  mockCdc.TxState=0;
}
static void command(const char *text, const char *expected)
{
  receive(text); drain();
  if(!strstr(replies,expected)) { printf("Expected [%s] got [%s]\n",expected,replies); assert(0); }
}
#if MOTOR_HW_VERIFIED
static void readyRun(void)
{
  resetAll(); independentStop=1; service(0,1); service(MOTOR_USB_STABLE_MS,1);
  assert(Motor_SetBrake(0)==MOTOR_OK);
  assert(Motor_Start()==MOTOR_ERR_DISABLED);
  assert(Motor_SetEnable(1)==MOTOR_OK);
  assert(Motor_GetData()->state==MOTOR_READY);
  assert(mockGPIOB.ODR & GPIO_PIN_10);
  assert(Motor_SetPWM(50)==MOTOR_OK);
  assert(Motor_Start()==MOTOR_OK);
  assert(!(mockGPIOB.ODR & GPIO_PIN_10));
  independentStop=0;
}
#endif
static void testProtocol(void)
{
  unsigned int i;
  const unsigned int duties[]={0,25,50,75,100};
  char text[32], expected[32], status[MOTOR_STATUS_CAPACITY];
  resetAll();
  assert(Motor_GetData()->state==MOTOR_DISABLED && mockTim3.CCR1==1000);
  assert(mockGPIOB.ODR & GPIO_PIN_10);
  for(i=0;i<5;i++) {
    snprintf(text,sizeof(text),"PWM=%u\r\n",duties[i]);
    snprintf(expected,sizeof(expected),"OK PWM=%u",duties[i]);
    command(text,expected); assert(mockTim3.CCR1==duties[i]*10);
    assert(mockGPIOB.ODR & GPIO_PIN_10);
  }
  command("PWM=101\nPWM=-1\nPWM=25.5\npwm=25\nPWM=25x\nPWM=\n", "ERR");
  assert(mockTim3.CCR1==1000);
  command("FR=2\nBRK=2\nEN=2\n", "ERR RANGE");
  receive("PW"); CDC_ServiceRx_FS(); assert(mockTim3.CCR1==1000);
  receive("M=75\r"); assert(mockTim3.CCR1==1000); drain();
  assert(mockTim3.CCR1==750);
  command("PWM=25\nPWM=50\rPWM=100\r\n", "OK PWM=100");
  command("PWM=00000000000000000000000000000000000000000025\n", "ERR LINE_TOO_LONG");
  command("hello", "OK hello"); command("HELP\n", "START");
  command("STATUS\r\n", "OK STATUS");
  assert(strstr(replies,"SPEED_VALID=0") && strstr(replies,"SPEED_STATUS=WAITING"));
  assert(Motor_FormatStatus(status,sizeof(status),1)>0);
  /* 0 Hz cannot prove stop. Test timeout distinct from never seen. */
  edge(100U); edge(10100U); assert(Motor_GetRPM()==1000);
  service(1010,1);
  assert(MotorSpeed_Get()->status==SPEED_TIMEOUT && !MotorSpeed_Get()->valid);
  command("STATUS\n", "SPEED_STATUS=TIMEOUT");
  assert(strstr(replies,"RPM=0") && strstr(replies,"SPEED_VALID=0"));
  puts("PASS: unchanged PWM 0/25/50/75/100, strict protocol, deferred IRQ, CR/LF/CRLF, split/coalesced/long lines, hello/HELP/STATUS, zero distinction");
}
static void testSpeedLayer(void)
{
  uint32_t hz[]={100,500,1000}; unsigned int i;
  for(i=0;i<3;i++) {
    resetAll(); edge(100); edge(100+1000000U/hz[i]);
    assert(Motor_GetFrequency()==hz[i]*100);
    assert(Motor_GetRPM()==hz[i]*10);
    assert(MotorSpeed_Get()->filteredRpm==hz[i]*10);
  }
  resetAll(); edge(0); edge(10000); edge(12000);
  assert(Motor_GetRPM()==5000 && MotorSpeed_Get()->filteredRpm==3000);
  edge(12001); assert(MotorSpeed_Get()->status==SPEED_ANOMALY);
  assert(!MotorSpeed_Get()->valid && MotorSpeed_Get()->errors==1);
  edge(13000); edge(14000); assert(Motor_GetRPM()==10000);
  assert(MotorSpeed_Get()->filteredRpm==10000);
  mockMs=500; Speed_Report(); CDC_ServiceTx_FS();
  assert(strstr((char*)cdcSpeedMessage,"FREQ=")!=NULL || mockCdc.TxState);
  puts("PASS: real 100/500/1000Hz -> 1000/5000/10000RPM, raw vs average, anomaly/filter reset, 500ms reporting");
}
static void testTx(void)
{
  uint8_t source[]="owned", saved[1024]; unsigned int i;
  resetAll();
  assert(CDC_Transmit_FS(source,5)==USBD_OK); source[0]='X';
  assert(mockCdc.TxBuffer[0]=='o');
  memcpy(saved,mockCdc.TxBuffer,5);
  receive("STATUS\nPWM=25\n"); CDC_ServiceRx_FS();
  mockMs=500; Speed_Report(); CDC_ServiceTx_FS();
  assert(memcmp(saved,mockCdc.TxBuffer,5)==0);
  assert(CDC_Transmit_FS(source,5)==USBD_BUSY); drain();
  assert(strstr(replies,"OK STATUS") && strstr(replies,"OK PWM=25"));
  /* Backpressure must not execute success commands without reply capacity. */
  for(i=0;i<110;i++) receive("PWM=75\n");
  CDC_ServiceRx_FS(); assert(cdcEchoCount<=CDC_ECHO_QUEUE_SIZE);
  drain(); assert(mockTim3.CCR1==750);
  resetAll(); for(i=0;i<200;i++) receive("PWM=75\n");
  drain(); assert(Motor_GetData()->fault==MOTOR_FAULT_COMM_OVERFLOW);
  assert(mockTim3.CCR1==1000 && (mockGPIOB.ODR & GPIO_PIN_10));
  receive("PWM=25"); CDC_ServiceRx_FS(); CDC_DeInit_FS(); CDC_Init_FS();
  command("STATUS\n", "OK STATUS");
  assert(mockTim3.CCR1==1000);
  puts("PASS: TX BUSY ownership, response/report serialization, backpressure, RX overflow fault, reconnect clears stale commands");
}
static void testSafety(void)
{
  resetAll();
#if !MOTOR_HW_VERIFIED
  assert(Motor_SetEnable(1)==MOTOR_ERR_HW);
  assert(Motor_SetBrake(0)==MOTOR_ERR_HW);
  assert(Motor_SetDirection(1)==MOTOR_ERR_HW);
  assert(Motor_Start()==MOTOR_ERR_HW);
  command("START\n", "ERR HW_UNVERIFIED");
  assert(mockGPIOB.ODR & GPIO_PIN_10);
  puts("PASS: shipping firmware locked, cannot arm/start/change direction/release brake");
#else
  uint32_t dirBefore;
  assert(Motor_SetEnable(1)==MOTOR_ERR_STOP);
  independentStop=1; service(0,1); service(500,1);
  assert(Motor_SetBrake(1)==MOTOR_PENDING);
  service(501,1); service(1001,1);
  assert(Motor_SetEnable(1)==MOTOR_ERR_BRAKE);
  readyRun();
  edge(600000); edge(602000); service(602,1);
  dirBefore=mockGPIOB.ODR & GPIO_PIN_0;
  assert(Motor_SetDirection(1)==MOTOR_PENDING);
  assert(Motor_GetData()->state==MOTOR_STOPPING);
  assert(mockGPIOB.ODR & GPIO_PIN_10);
  assert((mockGPIOB.ODR & GPIO_PIN_0)==dirBefore);
  service(2000,1); assert(Motor_GetData()->state==MOTOR_STOPPING);
  service(602+MOTOR_STOP_TIMEOUT_MS,1);
  assert(Motor_GetData()->fault==MOTOR_FAULT_STOP_TIMEOUT);
  assert((mockGPIOB.ODR & GPIO_PIN_0)==dirBefore);
  assert(Motor_ClearFault()==MOTOR_ERR_STOP);
  independentStop=1; service(21000,1); service(21500,1);
  assert(Motor_ClearFault()==MOTOR_OK);
  assert(Motor_GetData()->state==MOTOR_DISABLED);
  /* Independent proof plus zero feedback can confirm; no pulses alone cannot. */
  readyRun(); assert(Motor_SetDirection(1)==MOTOR_PENDING);
  independentStop=1; service(501,1); service(1001,1);
  assert(Motor_GetData()->direction==1 && Motor_GetData()->state==MOTOR_READY);
  assert(!Motor_GetData()->driveEnabled && (mockGPIOB.ODR & GPIO_PIN_0));
  readyRun();
  edge(600000); edge(602000); service(602,1);
  assert(Motor_SetBrake(1)==MOTOR_PENDING);
  assert(Motor_GetData()->brake==0 && !Motor_GetData()->driveEnabled);
  assert(Motor_Start()!=MOTOR_OK);
  independentStop=1; service(603,1); service(1103,1);
  assert(Motor_GetData()->state==MOTOR_STOPPING && !Motor_GetData()->brake);
  service(1602,1); service(2102,1);
  assert(Motor_GetData()->state==MOTOR_BRAKING && Motor_GetData()->brake);
  assert(Motor_SetEnable(1)==MOTOR_ERR_BRAKE);
  service(2602,1); assert(Motor_GetData()->state==MOTOR_DISABLED);
  assert(Motor_SetBrake(0)==MOTOR_OK && !Motor_GetData()->driveEnabled);
  readyRun(); service(500+MOTOR_START_FEEDBACK_MS,1);
  assert(Motor_GetData()->fault==MOTOR_FAULT_NO_SPEED);
  readyRun(); edge(600000); edge(610000); service(610,1);
  edge(610001); service(611,1);
  assert(Motor_GetData()->fault==MOTOR_FAULT_SPEED);
  readyRun(); service(600,0); service(1000,1);
  assert(Motor_GetData()->state==MOTOR_RUNNING);
  service(1100,0); service(2100,0);
#if MOTOR_USB_STOP_ON_LOSS
  assert(Motor_GetData()->fault==MOTOR_FAULT_USB);
  service(2200,1); assert(Motor_GetData()->state==MOTOR_FAULT);
#else
  assert(Motor_GetData()->state==MOTOR_RUNNING);
#endif
  readyRun(); assert(Motor_SetEnable(0)==MOTOR_PENDING);
  assert(Motor_Start()==MOTOR_ERR_DISABLED);
  resetAll(); mockGPIOB.CRH=0; Motor_Service(1);
  assert(Motor_GetData()->fault==MOTOR_FAULT_GPIO);
  assert(Motor_ClearFault()==MOTOR_ERR_FAULT);
  resetAll(); failTimer=1; Speed_Start();
  assert(Motor_GetData()->fault==MOTOR_FAULT_TIMER);
  resetAll(); failGpio=1; memset(&mockGPIOB,0,sizeof(mockGPIOB));
  Motor_Init(); assert(Motor_GetData()->fault==MOTOR_FAULT_GPIO);
  resetAll(); htim3.Instance=NULL; Motor_RaiseFault(MOTOR_FAULT_INIT);
  assert(Motor_GetData()->fault==MOTOR_FAULT_INIT);
  htim3.Instance=&mockTim3;
  puts("PASS: READY/START interlock, live reverse and brake coast first, independent stop proof, stop timeout, brake latch/release, SPEED faults, USB debounce/no restart, EN off, GPIO/timer failure");
#endif
}

static void testEnableMapping(void)
{
  unsigned int fault;
  char status[MOTOR_STATUS_CAPACITY];
  resetAll();
  assert(MOTOR_EN_ACTIVE_GPIO==0);
  assert(((mockGPIOB.CRH>>8)&15)==GPIO_MODE_OUTPUT_PP);
  assert(mockGPIOB.ODR & GPIO_PIN_10);
#if !MOTOR_HW_VERIFIED
  assert(((mockGPIOB.CRL>>4)&15)==GPIO_MODE_INPUT);
  command("EN=1\nSTART\nFR=1\nBRK=1\n", "ERR HW_UNVERIFIED");
  assert(!Motor_GetData()->enableAllowed && !Motor_GetData()->driveEnabled);
  assert(Motor_GetData()->state==MOTOR_DISABLED);
  assert(mockGPIOB.ODR & GPIO_PIN_10);
  MotorPort_Enable(1); /* Defense in depth in the adapter itself. */
  assert(mockGPIOB.ODR & GPIO_PIN_10);
#else
  MotorPort_Enable(1); assert(!(mockGPIOB.ODR & GPIO_PIN_10));
  MotorPort_Enable(0); assert(mockGPIOB.ODR & GPIO_PIN_10);
  independentStop=1; service(0,1); service(500,1);
  command("EN=1\n", "OK EN=ON DRIVE_EN=0 STATE=READY");
  assert(mockGPIOB.ODR & GPIO_PIN_10); /* Permission alone never energizes EN. */
  command("STATUS\n", "EN=ON,DRIVE_EN=0,STATE=READY");
  command("START\n", "OK START STATE=RUNNING");
  assert(!(mockGPIOB.ODR & GPIO_PIN_10));
  command("STATUS\n", "EN=ON,DRIVE_EN=1,STATE=RUNNING");
  command("EN=0\n", "OK EN=PENDING");
  assert(mockGPIOB.ODR & GPIO_PIN_10);
  assert(!Motor_GetData()->enableAllowed && !Motor_GetData()->driveEnabled);
  command("START\n", "ERR EN_DISABLED");
  readyRun(); command("STOP\n", "OK STOP=PENDING");
  assert(mockGPIOB.ODR & GPIO_PIN_10);
  assert(mockTim3.CCR1==1000);
  service(1001,1); assert(!Motor_GetData()->stopConfirmed);
#endif
  resetAll(); command("EN=0\n", "OK EN=OFF DRIVE_EN=0 STATE=DISABLED");
  edge(0); edge(2000); /* Rotation can be measured while software is disabled. */
  assert(Motor_FormatStatus(status,sizeof(status),1));
  assert(strstr(status,"FREQ=500.00,RPM=5000"));
  assert(strstr(status,"EN=OFF,DRIVE_EN=0,STATE=DISABLED"));
  assert(strstr(status,"SPEED_VALID=1"));
  assert(mockGPIOB.ODR & GPIO_PIN_10);
  for (fault=MOTOR_FAULT_GPIO; fault<=MOTOR_FAULT_INIT; ++fault) {
    resetAll(); mockGPIOB.ODR &= ~GPIO_PIN_10;
    Motor_RaiseFault((MotorFault)fault);
    assert(mockGPIOB.ODR & GPIO_PIN_10);
    assert(!Motor_GetData()->driveEnabled && Motor_GetData()->state==MOTOR_FAULT);
    assert(Motor_Start()==MOTOR_ERR_FAULT);
  }
  resetAll(); mockGPIOB.ODR &= ~GPIO_PIN_10; Motor_EmergencyOff();
  assert(mockGPIOB.ODR & GPIO_PIN_10);
  assert(mockTim3.CCR1==1000);
  /* Pre-init emergency path can preload ODR; it cannot establish reset voltage. */
  memset(&mockGPIOB,0,sizeof(mockGPIOB)); htim3.Instance=NULL;
  Motor_EmergencyOff(); assert(mockGPIOB.ODR & GPIO_PIN_10);
  assert(mockGPIOB.CRH==0); htim3.Instance=&mockTim3;
  puts("PASS: direct active-low EN, HIGH preload before MODE, permission/START separation, locked adapter, STOP/all fault/emergency HIGH, disabled with valid RPM");
}
static void checkSpeedRow(uint32_t raw, uint32_t avg, const char *validity)
{
  char row[MOTOR_STATUS_CAPACITY];
  unsigned long hi,lo,rpm,ahi,alo,arpm;
  assert(Motor_FormatStatus(row,sizeof(row),0));
  assert(sscanf(row,"FREQ=%lu.%lu,RPM=%lu,FREQ_AVG=%lu.%lu,RPM_AVG=%lu",
      &hi,&lo,&rpm,&ahi,&alo,&arpm)==6);
  assert(hi*100+lo==raw && ahi*100+alo==avg);
  assert(rpm==(raw+5)/10 && arpm==(avg+5)/10);
  assert(strstr(row,validity));
  command("STATUS\n","OK STATUS");
  assert(strcmp(replies+strlen("OK STATUS "),row)==0);
}
static void testSpeedConsistency(void)
{
  const uint32_t hz[]={100,500,1000}; unsigned int i;
  uint64_t ticks;
  resetAll(); checkSpeedRow(0,0,"SPEED_VALID=0,SPEED_STATUS=WAITING");
  for(i=0;i<3;i++) {
    resetAll(); edge(0); edge(1000000/hz[i]);
    checkSpeedRow(hz[i]*100,hz[i]*100,"SPEED_VALID=1,SPEED_STATUS=NORMAL");
  }
  resetAll(); edge(0); edge(10000); /* First published sample: 100 Hz. */
  mockMs=12; injectEdgeOnRestore=12000;
  Speed_Service(); /* ISR fires immediately after restoring interrupts. */
  assert(!injectEdgeOnRestore && speedState.periodTicks==2000);
  checkSpeedRow(10000,10000,"SPEED_VALID=1,SPEED_STATUS=NORMAL");
  Speed_Service(); checkSpeedRow(50000,30000,"SPEED_VALID=1,SPEED_STATUS=NORMAL");
  for(i=0;i<20;i++) Speed_Service(); /* Same capture must not re-enter average. */
  checkSpeedRow(50000,30000,"SPEED_VALID=1,SPEED_STATUS=NORMAL");
  resetAll(); ticks=0; edge(ticks);
  for(i=1;i<=6;i++) {ticks+=1000000/(100*i);edge(ticks);}
  /* 100,200,300.03,400,500,600.24 Hz -> latest five average 400.05 Hz. */
  checkSpeedRow(60024,40005,"SPEED_VALID=1,SPEED_STATUS=NORMAL");
  mockMs=500; Speed_Service(); Speed_Report(); drain();
  assert(strstr(replies,"FREQ=600.24,RPM=6002,FREQ_AVG=400.05,RPM_AVG=4001,"));
  service(speedState.lastPulseMs+SPEED_TIMEOUT_MS,1);
  checkSpeedRow(0,0,"SPEED_VALID=0,SPEED_STATUS=TIMEOUT");
  assert(!Motor_GetData()->stopConfirmed);
  resetAll(); edge(0); edge(10000); edge(10001);
  checkSpeedRow(0,0,"SPEED_VALID=0,SPEED_STATUS=ANOMALY");
  edge(11000); edge(12000);
  checkSpeedRow(100000,100000,"SPEED_VALID=1,SPEED_STATUS=NORMAL");
  resetAll(); edge(0); edge(100); /* Largest accepted frequency, no overflow. */
  checkSpeedRow(1000000,1000000,"SPEED_VALID=1,SPEED_STATUS=NORMAL");
  mockPrimask=1; Speed_Service(); assert(mockPrimask==1); mockPrimask=0;
  puts("PASS: same-row raw/RPM and five-sample average/RPM, fractional rounding, ISR after atomic snapshot, no duplicate samples, timeout/anomaly clears all fields, periodic/STATUS equality");
}

static void testModeIsolation(void)
{
#if !MOTOR_DEBUG_MODE
  resetAll();
  command("CONFIRM_STOP\n", "ERR DEBUG_ONLY CMD=CONFIRM_STOP");
  assert(!Motor_GetData()->debugStopAck && !Motor_GetData()->stopConfirmed);
  command("STATUS\n", "MODE=NORMAL");
#if !MOTOR_HW_VERIFIED
  assert(strstr(replies,"BRK_GPIO=INPUT"));
  command("DIR=REV\n", "ERR HW_UNVERIFIED CMD=DIR");
#else
  command("DIR=REV\n", "OK DIR=PENDING STATE=STOPPING DRIVE_EN=0");
  assert(!(mockGPIOB.ODR & GPIO_PIN_0));
#endif
  assert(MotorPort_EnableLatch()==1);
  puts("PASS NORMAL: manual stop acknowledgement rejected, DIR alias retains hardware/independent-stop gates, no DEBUG output control");
#endif
}
int main(void)
{
  testModeIsolation();
  testFrequency(); testRaces(); testProtocol(); testSpeedLayer(); testTx(); testSafety(); testEnableMapping(); testSpeedConsistency();
  assert(mockPrimask==0);
  puts("ALL MOTOR TESTS PASSED (actual firmware modules + mocked HAL/USB, no hardware)");
  return 0;
}
