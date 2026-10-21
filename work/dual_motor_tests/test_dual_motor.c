/* Full firmware integration: real state machine/ports/PI/USB/ISR, mock HAL only. */
#define main single_reference_main
#include "../motor_tests/test_motor.c"
#undef main
#include "dual_motor_config.h"
#include "motor_pid.h"
#include <math.h>
#include <limits.h>

static uint32_t seq[2];
static void sample(uint8_t index,uint32_t rpm)
{
  SpeedCaptureState c={0};
  uint32_t ppr=index==0U ? MOTOR_PPR : MOTOR2_PPR;
  c.status=SPEED_NORMAL; c.haveEdge=c.validPeriod=1U;
  c.periodTicks=60000000ULL/((uint64_t)rpm*ppr);
  c.lastPulseMs=mockMs; c.sequence=++seq[index];
  MotorSpeed_UpdateChannel(index,&c,mockMs);
}
static void advance(uint32_t now,uint32_t rpm1,uint32_t rpm2)
{
  mockMs=now; sample(0U,rpm1); sample(1U,rpm2);
  Motor_Service(1U); DualMotor_Service(1U);
}
static void stable(void)
{
  DualMotor_Service(1U); Motor_Service(1U);
  mockMs+=500U;
  DualMotor_Service(1U); Motor_Service(1U);
}
static void resetDual(void)
{
  resetAll(); seq[0]=seq[1]=0U;
}
static void edge2(uint64_t ticks)
{
  while(speed2EpochTicks+65536U<=ticks) {
    mockTim4.SR=TIM_FLAG_UPDATE; mockTim4.CNT=0U;
    Speed_TIM4_IRQHandler();
  }
  mockMs=(uint32_t)(ticks/1000U);
  mockTim4.CCR1=(uint32_t)(ticks%65536U);
  mockTim4.CNT=mockTim4.CCR1; mockTim4.SR=TIM_FLAG_CC1;
  Speed_TIM4_IRQHandler(); Speed_Service();
}
static void assertOff(void)
{
  assert(MotorPort_EnableLatch()==1U && MotorPort2_EnableLatch()==1U);
  assert(!Motor_GetData()->driveEnabled && !DualMotor_Get()->motor[1].driveEnabled);
  assert(!DualMotor_PidAutomatic());
}
static void testCaptureAndPwm(void)
{
  resetDual();
  command("PWM1=25\nPWM2=75\n","OK PWM2=75");
  assert(mockTim3.CCR1==250U && mockTim3.CCR2==750U);
  command("PWM2=20\n","OK PWM2=20");
  assert(mockTim3.CCR1==250U && mockTim3.CCR2==200U);
  assertOff();
  edge(65000U); edge2(65000U);
  /* Both timers have pending capture + update across their own wrap. */
  mockTim2.CCR1=4464U; mockTim2.CNT=4465U;
  mockTim4.CCR1=14464U; mockTim4.CNT=14465U;
  mockTim2.SR=mockTim4.SR=TIM_FLAG_CC1|TIM_FLAG_UPDATE;
  mockMs=80U; Speed_TIM4_IRQHandler(); Speed_TIM2_IRQHandler(); Speed_Service();
  assert(speedState.periodTicks==5000U && speedState2.periodTicks==15000U);
  assert(speedEpochTicks==65536U && speed2EpochTicks==65536U);
  assert(MotorSpeed_GetChannel(0U)->frequencyCentiHz==20000U);
  assert(MotorSpeed_GetChannel(1U)->frequencyCentiHz==6667U);
  mockTim4.SR=TIM_FLAG_CC1|TIM_FLAG_CC1OF;
  Speed_TIM4_IRQHandler(); Speed_Service();
  assert(MotorSpeed_GetChannel(1U)->errors==1U && !MotorSpeed_GetChannel(1U)->valid);
  assert(MotorSpeed_GetChannel(0U)->errors==0U && MotorSpeed_GetChannel(0U)->valid);
  resetDual(); edge2(65000U); edge2(365000U);
  assert(speedState2.periodTicks==300000U);
  assert(MotorSpeed_GetChannel(1U)->frequencyCentiHz==333U);
  mockMs=speedState2.lastPulseMs+SPEED_TIMEOUT_MS;
  Speed_Service();
  assert(!MotorSpeed_GetChannel(1U)->valid &&
      MotorSpeed_GetChannel(1U)->status==SPEED_TIMEOUT);
  resetDual(); edge2(60000U);
  mockTim4.CCR1=65000U; mockTim4.CNT=65535U; mockTim4.SR=TIM_FLAG_CC1;
  injectWrapOnCounter=1U; Speed_TIM4_IRQHandler();
  assert(speedState2.lastTicks==65000U && speed2EpochTicks==65536U);
  resetDual(); speed2EpochTicks=(uint64_t)1U<<32;
  edge2(((uint64_t)1U<<32)+65000U); edge2(((uint64_t)1U<<32)+75000U);
  assert(speedState2.periodTicks==10000U);
  assert(speedState.sequence==0U);
  puts("PASS DUAL: independent CCR1/CCR2, simultaneous TIM2/TIM4 capture, overflow/race/overcapture, low-speed timeout, 64-bit timestamp");
}
static void testProtocolAndLocks(void)
{
  char row[MOTOR_STATUS_CAPACITY];
  resetDual(); stable();
  command("KP1=0.021\nKI1=0.011\nKP2=0.032\nKI2=0.012\nKD2=0.001\n","OK KD2=0.001");
  assert(DualMotor_Get()->motor[0].kp!=DualMotor_Get()->motor[1].kp);
  command("PWM2=-1\nKP2=nan\nKI2=1e-2\nKD1=.1\nRPM=1.5\n","ERR INVALID_VALUE");
  command("PWM2=101\nKP2=1.001\nPID=01\n","ERR RANGE");
  command("STATUS2\n","M2_SPEED_STATUS=WAITING");
  assert(Motor_FormatStatus(row,sizeof(row),1U));
  /* Require exactly one common target and one system calibration key. */
  {
    const char *p=strstr(row,",TARGET_RPM=");
    const char *q=strstr(row,",PID_CAL=");
    assert(p && q && !strstr(p+1,",TARGET_RPM=") && !strstr(q+1,",PID_CAL="));
  }
#if !MOTOR_HW_VERIFIED || !DUAL_MOTOR2_HW_VERIFIED || !MOTOR_PID_PPR_VERIFIED || \
    !MOTOR2_PPR_VERIFIED || !MOTOR2_RANGE_VERIFIED || !MOTOR2_PWM_VERIFIED || \
    !MOTOR_PID_RANGE_VERIFIED || !DUAL_M1_DIRECTION_VERIFIED || !DUAL_M2_DIRECTION_VERIFIED
  assert(!DualMotor_Calibrated());
  command("RPM=1500\n","ERR CALIBRATION_REQUIRED");
  command("START_BOTH\n","ERR CALIBRATION_REQUIRED");
  command("PID=1\n","ERR CALIBRATION_REQUIRED");
  assertOff();
#endif
#if MOTOR_DEBUG_MODE && !MOTOR2_DEBUG_WIRING_VERIFIED
  command("START2\n","ERR HW_UNVERIFIED");
#elif !MOTOR_DEBUG_MODE
  command("START2\n","ERR HW_UNVERIFIED");
#endif
  puts("PASS DUAL: strict new commands, unique status keys, production calibration/hardware/direction/wiring locks, no implicit enable");
  {
    uint8_t index; unsigned int length;
    for(index=0U;index<2U;index++) {
      MotorSpeedData *s=(MotorSpeedData*)MotorSpeed_GetChannel(index);
      s->errors=UINT_MAX; s->rpm=s->filteredRpm=100000U;
      s->frequencyCentiHz=s->filteredCentiHz=1000000U;
    }
    length=Motor_FormatStatus(row,sizeof(row),1U);
    assert(length>0U && length<sizeof(row) && strstr(row,"DIFF_VALID="));
    printf("PASS DUAL: status max counters/RPM fits %u byte buffer (%u bytes)\n",
        (unsigned int)sizeof(row),length);
  }
}
static void testManual2(void)
{
#if MOTOR_DEBUG_MODE && MOTOR2_DEBUG_WIRING_VERIFIED
  resetDual();
  command("START2\n","ERR USB_UNSTABLE");
  stable(); command("START2\n","ERR MANUAL_STOP_REQUIRED");
  command("CONFIRM_STOP2\nSTART2\n","OK START2");
  assert(MotorPort_EnableLatch()==1U && MotorPort2_EnableLatch()==0U);
  command("EN=1\nSTART1\nDIR=REV\n","ERR DRIVE_ENABLED");
  command("PWM2=80\n","OK PWM2=80"); assert(mockTim3.CCR2==800U);
  command("STOP\n","OK STOP"); assertOff();
  command("START2\n","ERR MANUAL_STOP_REQUIRED");
  command("CONFIRM_STOP2\nSTART2\n","OK START2");
  mockMs=600U; DualMotor_Service(0U);
  mockMs=1600U; DualMotor_Service(0U); assertOff();
  assert(DualMotor_Get()->faultCode==DUAL_FAULT_USB);
  mockMs=1700U; DualMotor_Service(1U); Motor_Service(1U);
  mockMs=2200U; DualMotor_Service(1U); Motor_Service(1U);
  command("CONFIRM_BOTH_STOP\nCLEAR_BOTH_FAULT\n","OK DUAL_ACK");
  assertOff();
  assert(DualMotor_Get()->state==DUAL_SYSTEM_IDLE);
  puts("PASS DUAL: controlled M2-only debug, wiring/USB/one-use stop acknowledgement, M1 exclusion, USB linked fault, explicit clear without restart");
#endif
}
#if MOTOR_HW_VERIFIED && DUAL_MOTOR2_HW_VERIFIED && MOTOR_PID_PPR_VERIFIED && \
    MOTOR2_PPR_VERIFIED && MOTOR2_RANGE_VERIFIED && MOTOR2_PWM_VERIFIED && \
    MOTOR_PID_RANGE_VERIFIED && DUAL_M1_DIRECTION_VERIFIED && DUAL_M2_DIRECTION_VERIFIED
static void stoppedAndStable(void)
{
  independentStop=independentStop2=1U; stable();
#if MOTOR_DEBUG_MODE
  command("CONFIRM_BOTH_STOP\n","OK DUAL_ACK");
#endif
}
static void beginBoth(void)
{
  resetDual(); stoppedAndStable();
  command("PWM1=70\nPWM2=72\nRPM=1500\n","OK RPM=1500");
  command("KP1=0.020\nKI1=0.010\nKP2=0.030\nKI2=0.015\n","OK KI2=0.015");
  command("START_BOTH\n","OK START_BOTH");
  assert(Motor_GetData()->state==MOTOR_RUNNING && Motor_GetData()->pwm==70U);
  assert(MotorPort_EnableLatch()==0U && MotorPort2_EnableLatch()==0U);
  assert(Motor_GetData()->direction==0U && MotorPort_DirectionLatch()==0U);
  assert(MotorPort2_DirectionLatch()==1U);
  independentStop=independentStop2=0U;
}
static void beginPI(void)
{
  beginBoth(); advance(600U,1000U,1800U);
  command("PID=1\n","OK PID=1 CTRL=PID");
  assert(mockTim3.CCR1==700U && mockTim3.CCR2==720U);
}
static void testStartInterlocks(void)
{
  resetDual();
  command("START_BOTH\n","ERR USB_UNSTABLE");
  stable();
#if MOTOR_DEBUG_MODE
  command("START_BOTH\n","ERR MANUAL_STOP_REQUIRED");
#else
  command("START_BOTH\n","ERR STOP_UNCONFIRMED");
#endif
  assertOff();
  stoppedAndStable(); command("RPM=1500\n","OK RPM=1500");
  command("START_BOTH\n","ERR RANGE");
  assertOff();
  command("PWM1=70\nPWM2=72\n","OK PWM2=72");
  mockTim3.CCER&=~TIM_CCER_CC2E;
  command("START_BOTH\n","ERR STATE"); assertOff();
  puts("PASS DUAL: complete USB/stop/PWM/target/channel startup checks");
}
static void testIndependentPI(void)
{
  uint32_t t; float i0,i1;
  beginPI(); advance(700U,1000U,1800U);
  for(t=800U;t<=2600U;t+=100U) { advance(t,1000U,1800U); }
  assert(DualMotor_Get()->motor[0].pwm<70U);
  assert(DualMotor_Get()->motor[1].pwm>72U);
  assert(mockTim3.CCR1==DualMotor_Get()->motor[0].pwm*10U);
  assert(mockTim3.CCR2==DualMotor_Get()->motor[1].pwm*10U);
  assert(DualMotor_Get()->motor[0].integral!=DualMotor_Get()->motor[1].integral);
  i0=DualMotor_Get()->motor[0].integral; i1=DualMotor_Get()->motor[1].integral;
  mockMs=2700U; DualMotor_Service(1U); /* no new sequence */
  assert(i0==DualMotor_Get()->motor[0].integral && i1==DualMotor_Get()->motor[1].integral);
  assert(DualMotor_Get()->motor[1].pidState==DUAL_PID_WAIT_SAMPLE);
  command("PWM=50\nPWM1=50\nPWM2=50\n","ERR PID_ACTIVE");
  command("FR=1\nDIR=REV\nBRK=1\nEN=1\nSTART1\nSTART2\nPID1=1\n","ERR");
  assert(MotorPort_DirectionLatch()==0U && MotorPort2_DirectionLatch()==1U);
  i0=(float)mockTim3.CCR1; i1=(float)mockTim3.CCR2;
  command("PID=0\n","OK PID=0 CTRL=MANUAL");
  assert((float)mockTim3.CCR1==i0 && (float)mockTim3.CCR2==i1);
  command("PWM1=60\nPWM2=80\n","OK PWM2=80");
  assert(mockTim3.CCR1==600U && mockTim3.CCR2==800U);
  command("PID=1\n","OK PID=1 CTRL=PID");
  assert(mockTim3.CCR1==600U && mockTim3.CCR2==800U);
  command("RPM=1000\n","OK RPM=1000");
  assert(DualMotor_Get()->targetRpm==1000U);
  command("STOP\n","OK STOP"); assertOff();
  advance(2800U,1500U,1500U); assertOff();
  puts("PASS DUAL: independent PI integrals, inverse error signs, unequal PWM, no-sample freeze, fixed opposite direction, bumpless manual/auto, STOP priority");
  beginPI(); command("PID=0\nKP1=0\nKI1=0.010\nPID=1\n","OK PID=1");
  advance(700U,1000U,1800U); i0=DualMotor_Get()->motor[0].integral;
  advance(850U,1000U,1800U);
  assert(fabsf(DualMotor_Get()->motor[0].integral-i0-0.0225f)<0.0002f);
  puts("PASS DUAL: actual 150ms elapsed-time integration");
}
static void testLinkedFaults(void)
{
  uint8_t index;
  for(index=0U;index<2U;index++) {
    beginPI();
    ((MotorSpeedData*)MotorSpeed_GetChannel(index))->valid=0U;
    DualMotor_Service(1U);
    assert(DualMotor_Get()->faultSource==index+1U); assertOff();
    assert(DualMotor_Get()->motor[index].pidState==DUAL_PID_FEEDBACK_LOST);
    beginBoth();
    ((MotorSpeedData*)MotorSpeed_GetChannel(index))->errors++;
    DualMotor_Service(1U);
    assert(DualMotor_Get()->faultSource==index+1U); assertOff();
  }
  beginPI(); mockMs=901U; DualMotor_Service(1U);
  assert(DualMotor_Get()->faultCode==DUAL_FAULT_M1_PID_CYCLE); assertOff();
  /* Only M1 has new samples: M2's stale scheduler is independent. */
  beginPI();
  for(mockMs=700U;mockMs<=900U;mockMs+=100U) { sample(0U,1200U); DualMotor_Service(1U); }
  mockMs=901U; sample(0U,1200U); DualMotor_Service(1U);
  assert(DualMotor_Get()->faultCode==DUAL_FAULT_M2_PID_CYCLE); assertOff();
  beginPI(); DualMotor_Service(0U);
  assert(DualMotor_Get()->faultCode==DUAL_FAULT_USB); assertOff();
  DualMotor_Service(1U); assertOff(); /* no reconnect restart */
  beginBoth(); Motor_RaiseFault(MOTOR_FAULT_COMM_OVERFLOW);
  assert(DualMotor_Get()->state==DUAL_SYSTEM_FAULT); assertOff();
  beginBoth(); (void)Motor_SetEnable(0U); assertOff();
  beginBoth(); (void)DualMotor_StopMotor2(); assertOff();
  beginBoth(); mockTim3.CCER&=~TIM_CCER_CC2E; DualMotor_Service(1U); assertOff();
  beginBoth(); mockGPIOB.ODR|=GPIO_PIN_11; DualMotor_Service(1U); assertOff();
  beginPI(); ((MotorSpeedData*)MotorSpeed_GetChannel(1U))->rpm=3001U;
  DualMotor_Service(1U); assert(DualMotor_Get()->faultCode==DUAL_FAULT_M2_RANGE); assertOff();
  beginBoth(); mockMs=3600U; sample(0U,1000U); DualMotor_Service(1U);
  assert(DualMotor_Get()->faultSource==2U); assertOff();
  beginPI(); command("RPM=0\n","OK RPM=0"); assertOff();
  beginPI(); receive("STOP_BOTH\n"); cdcEchoCount=CDC_ECHO_QUEUE_SIZE;
  CDC_ServiceRx_FS(); assertOff(); /* reply backpressure cannot hide STOP */
  puts("PASS DUAL: either speed/capture fault, M1/M2 cycle timeout, USB, legacy fault, EN withdrawal, STOP2/RPM0, CCR shutdown, latch mismatch, overspeed and reply backpressure disable both");
}
static void testModelAndSaturation(void)
{
  uint32_t t;
  float rpm1=1000.0f,rpm2=900.0f;
  FILE *f;
  beginBoth(); advance(600U,1000U,900U);
  assert(DualMotor_SetPidMode(1U)==MOTOR_OK);
  f=fopen("dual_model.csv","w"); assert(f);
  fprintf(f,"time_s,target_rpm,rpm1,rpm2,pwm1,pwm2,integral1,integral2\n");
  for(t=700U;t<=220600U;t+=100U) {
    float target=t<70000U ? 2200.0f : (t<140000U ? 3000.0f : 1000.0f);
    assert(DualMotor_SetTarget((uint32_t)target)==MOTOR_OK);
    rpm1+=0.1f/0.7f*(fminf(2400.0f,(100.0f-(float)DualMotor_Get()->motor[0].pwm)*50.0f)-rpm1);
    rpm2+=0.1f/0.9f*(fminf(2300.0f,(100.0f-(float)DualMotor_Get()->motor[1].pwm)*42.0f)-rpm2);
    advance(t,(uint32_t)(rpm1+(t%300U==0U ? 6.0f : -6.0f)),
              (uint32_t)(rpm2+(t%400U==0U ? 5.0f : -5.0f)));
    assert(DualMotor_Get()->state==DUAL_SYSTEM_RUNNING);
    assert(mockTim3.CCR1>=200U && mockTim3.CCR1<=900U);
    assert(mockTim3.CCR2>=200U && mockTim3.CCR2<=900U);
    assert(fabsf(DualMotor_Get()->motor[0].integral)<=100.001f);
    assert(fabsf(DualMotor_Get()->motor[1].integral)<=100.001f);
    if(t%1000U==0U) fprintf(f,"%.1f,%.0f,%.2f,%.2f,%u,%u,%.3f,%.3f\n",
       (double)t/1000.0,(double)target,(double)rpm1,(double)rpm2,
       DualMotor_Get()->motor[0].pwm,DualMotor_Get()->motor[1].pwm,
       (double)DualMotor_Get()->motor[0].integral,(double)DualMotor_Get()->motor[1].integral);
  }
  fclose(f);
  assert(fabsf(rpm1-1000.0f)<80.0f && fabsf(rpm2-1000.0f)<80.0f);
  assert(DualMotor_Get()->motor[0].pwm!=DualMotor_Get()->motor[1].pwm);
  printf("PASS DUAL MODEL: noisy common target steps/unreachable saturation/recovery, M1=%.1f M2=%.1f, independent PWM; SIMULATION ONLY\n",(double)rpm1,(double)rpm2);
}
static void testDiffMonitor(void)
{
#if DUAL_RPM_DIFF_MONITOR
  uint32_t t;
  beginPI();
  for(t=700U;t<=6600U;t+=100U) { advance(t,1500U,1500U); }
  assert(DualMotor_Get()->state==DUAL_SYSTEM_RUNNING);
  /* Short deviation and target-change grace must not trigger a fault. */
  for(t=6700U;t<7200U;t+=100U) { advance(t,1000U,2000U); }
  assert(DualMotor_Get()->state==DUAL_SYSTEM_RUNNING);
  assert(DualMotor_SetTarget(1600U)==MOTOR_OK);
  for(t=7200U;t<12000U;t+=100U) { advance(t,1000U,2000U); }
  assert(DualMotor_Get()->state==DUAL_SYSTEM_RUNNING);
  for(t=12000U;t<15000U && DualMotor_Get()->state!=DUAL_SYSTEM_FAULT;t+=100U) {
    advance(t,1000U,2000U);
  }
  assert(DualMotor_Get()->faultCode==DUAL_FAULT_RPM_DIFF); assertOff();
  puts("PASS DUAL: RPM difference startup/target/ramp grace, transient rejection, sustained difference linked stop");
#endif
}
#endif
int main(void)
{
  testCaptureAndPwm(); testProtocolAndLocks(); testManual2();
#if MOTOR_HW_VERIFIED && DUAL_MOTOR2_HW_VERIFIED && MOTOR_PID_PPR_VERIFIED && \
    MOTOR2_PPR_VERIFIED && MOTOR2_RANGE_VERIFIED && MOTOR2_PWM_VERIFIED && \
    MOTOR_PID_RANGE_VERIFIED && DUAL_M1_DIRECTION_VERIFIED && DUAL_M2_DIRECTION_VERIFIED
  testStartInterlocks();
#if !DUAL_RPM_DIFF_MONITOR
  testIndependentPI(); testLinkedFaults(); testModelAndSaturation();
#else
  testDiffMonitor();
#endif
#endif
  assert(mockPrimask==0U);
  puts("ALL DUAL MOTOR INTEGRATION TESTS PASSED (actual modules; mocked HAL/USB; NO HARDWARE)");
  return 0;
}
