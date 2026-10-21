/* Real controller, protocol, CDC and capture with mocked HAL; no COM access. */
#define main baseline_test_main
#include "test_motor.c"
#undef main
#include "motor_pid.h"
#include "motor_pid_config.h"
#include <math.h>
#include <limits.h>

#define BASE_PWM ((MOTOR_PID_PWM_DIRECTION<0) ? 70U : 30U)
static uint32_t sequence;
static void feedback(uint32_t now,uint32_t rpm)
{
  SpeedCaptureState c={0};
  c.status=SPEED_NORMAL; c.haveEdge=c.validPeriod=1U;
  c.periodTicks=60000000ULL/((uint64_t)rpm*MOTOR_PPR);
  c.lastPulseMs=now; c.sequence=++sequence;
  mockMs=now; MotorSpeed_Update(&c,now);
}
static void tick(uint32_t now,uint32_t rpm)
{ feedback(now,rpm); Motor_Service(1U); MotorPid_Service(1U); }
static void begin(void)
{
  resetAll(); sequence=0;
  Motor_Service(1U); mockMs=500U; Motor_Service(1U);
#if MOTOR_DEBUG_MODE
  assert(Motor_Start()==MOTOR_OK);
#elif MOTOR_HW_VERIFIED
  ((MotorData *)Motor_GetData())->stopConfirmed=1U;
  assert(Motor_SetEnable(1U)==MOTOR_OK); assert(Motor_Start()==MOTOR_OK);
#endif
}
static void setup(void)
{
  uint32_t i;
  begin(); assert(Motor_SetPWM(BASE_PWM)==MOTOR_OK);
  for(i=1;i<=5;i++) { tick(500U+100U*i,1500U); }
  assert(MotorPid_SetGain(0U,0.02f)==MOTOR_OK);
  assert(MotorPid_SetGain(1U,0.01f)==MOTOR_OK);
  assert(MotorPid_SetTarget(2000U)==MOTOR_OK);
  assert(MotorPid_SetMode(1U)==MOTOR_OK);
  assert(Motor_GetData()->pwm==BASE_PWM && mockTim3.CCR1==BASE_PWM*10U);
  tick(1100U,1500U); /* tracked first cycle, zero jump */
  assert(Motor_GetData()->pwm==BASE_PWM);
}
static void testDirectionAndModes(void)
{
  unsigned int i; uint8_t duty;
  setup();
  for(i=12;i<=31;i++) { tick(i*100U,1500U); }
#if MOTOR_PID_PWM_DIRECTION<0
  assert(Motor_GetData()->pwm<BASE_PWM);
#else
  assert(Motor_GetData()->pwm>BASE_PWM);
#endif
  command("PWM=50\r\n","ERR PID_ACTIVE");
  command("KI=0.02\n","ERR STATE");
  duty=Motor_GetData()->pwm;
  command("PID1=0\r","OK PID1=0 CTRL=MANUAL");
  assert(Motor_GetData()->pwm==duty && !MotorPid_Automatic());
  command("PWM=70\n","OK PWM=70");
  command("RPM1=1000\n","OK RPM1=1000 CTRL=MANUAL");
  command("PID1=1\n","OK PID1=1 CTRL=PID");
  assert(Motor_GetData()->pwm==70U);
  for(i=32;i<=55;i++) { tick(i*100U,1500U); }
#if MOTOR_PID_PWM_DIRECTION<0
  assert(Motor_GetData()->pwm>70U);
#else
  assert(Motor_GetData()->pwm<70U);
#endif
  command("STATUS\n","CTRL=PID,SINGLE_TARGET_RPM=1000");
  assert(strstr(replies,"PID_STATE=ACTIVE") && strstr(replies,"KP=0.020,KI=0.010,KD=0.000"));
  duty=Motor_GetData()->pwm;
  command("STOP\n","OK STOP");
  assert(!MotorPid_Automatic() && MotorPort_EnableLatch()==1U && mockTim3.CCR1==1000U);
  feedback(5600U,1500U); MotorPid_Service(1U);
  assert(MotorPort_EnableLatch()==1U && mockTim3.CCR1==1000U && MotorPid_Get()->integral==0.0f);
  (void)duty;
  puts("PASS PI: both error signs, bumpless takeover/manual release, PWM ownership, gain lock, ramp, STOP wins");
}
static void testFaults(void)
{
  uint32_t i; float integral;
  setup(); integral=MotorPid_Get()->integral;
  mockMs=1200U; MotorPid_Service(1U);
  assert(MotorPid_Get()->state==PID_WAIT_SAMPLE && MotorPid_Get()->integral==integral);
  mockMs=1401U; MotorPid_Service(1U);
  assert(!MotorPid_Automatic() && MotorPort_EnableLatch()==1U && Motor_GetData()->fault!=MOTOR_NO_FAULT);
  setup(); ((MotorSpeedData *)MotorSpeed_Get())->status=SPEED_TIMEOUT;
  MotorPid_Service(1U); assert(MotorPid_Get()->state==PID_FEEDBACK_LOST);
  setup(); ((MotorSpeedData *)MotorSpeed_Get())->valid=0U;
  mockMs=1150U; MotorPid_Service(1U);
  assert(MotorPid_Get()->state==PID_FEEDBACK_LOST && Motor_GetData()->fault==MOTOR_FAULT_NO_SPEED);
  setup(); ((MotorSpeedData *)MotorSpeed_Get())->filteredRpm=0U;
  MotorPid_Service(1U); assert(Motor_GetData()->fault==MOTOR_FAULT_NO_SPEED);
  setup(); ((MotorSpeedData *)MotorSpeed_Get())->errors++;
  MotorPid_Service(1U); assert(Motor_GetData()->fault==MOTOR_FAULT_NO_SPEED);
  setup(); feedback(1401U,1500U); MotorPid_Service(1U);
  assert(MotorPid_Get()->state==PID_CYCLE_TIMEOUT && Motor_GetData()->fault==MOTOR_FAULT_PID_CYCLE);
  setup(); MotorPid_Service(0U);
  assert(Motor_GetData()->fault==MOTOR_FAULT_USB && MotorPort_EnableLatch()==1U);
  Motor_Service(1U); assert(!MotorPid_Automatic());
  setup(); assert(Motor_SetEnable(0U)==MOTOR_OK || !MotorPid_Automatic());
  assert(!MotorPid_Automatic() && MotorPort_EnableLatch()==1U);
  setup(); assert(MotorPid_SetTarget(0U)==MOTOR_OK || !MotorPid_Automatic());
  assert(!MotorPid_Automatic() && MotorPort_EnableLatch()==1U);
  setup(); ((MotorSpeedData *)MotorSpeed_Get())->rpm=MOTOR_PID_RPM_MAX+1U;
  MotorPid_Service(1U); assert(Motor_GetData()->fault==MOTOR_FAULT_PID_RANGE);
  setup();
#if MOTOR_DEBUG_MODE
  assert(Motor_SetDirection(1U)==MOTOR_ERR_DRIVE_ENABLED && MotorPid_Automatic());
  assert(Motor_SetBrake(1U)==MOTOR_ERR_DRIVE_ENABLED && MotorPid_Automatic());
#else
  assert(Motor_SetDirection(1U)==MOTOR_PENDING && !MotorPid_Automatic());
  assert(MotorPort_EnableLatch()==1U);
  setup(); assert(Motor_SetBrake(1U)==MOTOR_PENDING && !MotorPid_Automatic());
  assert(MotorPort_EnableLatch()==1U);
#endif
  setup(); mockGPIOB.CRL=0U; MotorPid_Service(1U);
  assert(Motor_GetData()->fault==MOTOR_FAULT_GPIO && MotorPort_EnableLatch()==1U);
  setup(); for(i=0;i<200U;i++) { receive("RPM1=2000\n"); }
  CDC_ServiceRx_FS(); assert(Motor_GetData()->fault==MOTOR_FAULT_COMM_OVERFLOW);
  setup(); cdcEchoCount=CDC_ECHO_QUEUE_SIZE-1U; receive("STOP\n");
  CDC_ServiceRx_FS(); assert(!MotorPid_Automatic() && MotorPort_EnableLatch()==1U);
  assert(Motor_GetData()->fault==MOTOR_FAULT_COMM_OVERFLOW);
  puts("PASS PI: no-new-sample integral freeze, stale/invalid/zero/anomalous feedback, cycle timeout, USB, EN withdrawal, RPM1=0, over-range, GPIO, RX overflow");
}
static void testPidProtocol(void)
{
  resetAll();
  command("RPM1=1500\nKP=0.020\nKI=0.010\n","OK KI=0.010");
  command("PID1=1\n","ERR STATE");
  assert(MotorPort_EnableLatch()==1U && !MotorPid_Automatic());
  begin();
  command("RPM1=99\nRPM1=3001\n","ERR RANGE");
  command("RPM1=-1\nRPM1=1.0\nKP=nan\nKI=inf\nKD=1e-3\nKP=0.0001\nKP=\nKP=.1\nKP=0.1x\n","ERR INVALID_VALUE");
  command("KP=1.001\nKI=2\nKD=999999\nPID1=2\nPID1=01\n","ERR RANGE");
  command("KP=0.020\rKI=0.010\nKD=0\r\nRPM1=1500\n","OK RPM1=1500");
  assert(!MotorPid_Automatic());
  command("PID1=1\n","ERR FEEDBACK_INVALID");
  assert(MotorPid_SetGain(0U,NAN)==MOTOR_ERR_RANGE);
  assert(MotorPid_SetGain(1U,INFINITY)==MOTOR_ERR_RANGE);
  command("PID1=0\n","OK PID1=0");
  assert(Motor_GetData()->driveEnabled);
  puts("PASS PI protocol: strict decimal/range checks, NaN/Inf rejected, CR/LF/CRLF, targets/gains never enable");
}
static void testTimingAndDerivative(void)
{
  float before;
  setup(); assert(MotorPid_SetMode(0U)==MOTOR_OK);
  assert(MotorPid_SetGain(0U,0.0f)==MOTOR_OK);
  assert(MotorPid_SetGain(1U,0.001f)==MOTOR_OK);
  assert(MotorPid_SetGain(2U,0.01f)==MOTOR_OK);
  assert(MotorPid_SetMode(1U)==MOTOR_OK);
  tick(1200U,1500U); before=MotorPid_Get()->integral;
  tick(1350U,1500U);
  assert(fabsf((MotorPid_Get()->integral-before)-0.00225f)<0.00002f);
  tick(1450U,1510U); assert(MotorPid_Get()->derivative>0.0f);
  assert(MotorPid_Get()->kd==0.01f);
  puts("PASS PI: actual 150ms dt integration, optional filtered measurement derivative");
}
static float simulatedPWM(float effort)
{ return MOTOR_PID_PWM_DIRECTION<0 ? 100.0f-effort : effort; }
static void testModel(void)
{
  unsigned int i; float rpm=1500.0f, effort=30.0f, previous;
  FILE *csv=fopen("PI_model.csv","w"); assert(csv);
  setup(); fprintf(csv,"time_s,target,ramp,measured,pwm,integral\n");
  for(i=12U;i<2212U;i++) {
    uint32_t target=i<612U ? 2200U : (i<1412U ? 3000U : 1000U);
    assert(MotorPid_SetTarget(target)==MOTOR_OK);
    previous=MotorPid_Get()->output;
    /* Artificial first-order plant: 50 RPM per effort point, tau=0.7 s.
     * Loaded plant saturates at 2400 RPM to test integral recovery. */
    effort=Motor_GetData()->pwm;
    if(MOTOR_PID_PWM_DIRECTION<0) { effort=100.0f-effort; }
    rpm+=0.1f/0.7f*(fminf(2400.0f,50.0f*effort)-rpm);
    tick(i*100U,(uint32_t)(rpm+(float)((int)(i%5U)-2)*3.0f));
    assert(MotorPid_Automatic() && Motor_GetData()->fault==MOTOR_NO_FAULT);
    assert(Motor_GetData()->pwm>=MOTOR_PID_PWM_MIN && Motor_GetData()->pwm<=MOTOR_PID_PWM_MAX);
    assert(fabsf(MotorPid_Get()->integral)<=MOTOR_PID_INTEGRAL_LIMIT+0.001f);
    assert(fabsf(MotorPid_Get()->output-previous)<=0.201f);
    fprintf(csv,"%.1f,%u,%.1f,%.1f,%u,%.3f\n",i*0.1f,target,MotorPid_Get()->rampRpm,rpm,Motor_GetData()->pwm,MotorPid_Get()->integral);
    if(i==611U) { assert(fabsf(rpm-2200.0f)<70.0f); }
    if(i==1411U) { assert(rpm>2350.0f && rpm<2450.0f); }
  }
  assert(fabsf(rpm-1000.0f)<70.0f);
  fclose(csv);
  printf("PASS PI MODEL: noisy steps 2200/unreachable3000/1000 RPM, saturation/recovery, final %.1f RPM; SIMULATION ONLY\n",rpm);
  /* Direct actuator limit and reverse recovery with fixed, valid feedback. */
  setup();
  for(i=12U;i<2012U;i++) { assert(MotorPid_SetTarget(3000U)==MOTOR_OK); tick(i*100U,500U); }
  assert(fabsf(MotorPid_Get()->output-simulatedPWM(80.0f))<0.1f);
  for(;i<4012U;i++) { assert(MotorPid_SetTarget(100U)==MOTOR_OK); tick(i*100U,2500U); }
  assert(fabsf(MotorPid_Get()->output-simulatedPWM(10.0f))<0.1f);
  puts("PASS PI: upper/lower PWM saturation, integral clamp, recovery from sustained saturation");
}
int main(void)
{
  begin();
#if !MOTOR_PID_RANGE_VERIFIED || !MOTOR_PID_PPR_VERIFIED || !MOTOR_PID_PWM_VERIFIED || (!MOTOR_DEBUG_MODE && !MOTOR_HW_VERIFIED)
  assert(MotorPid_SetMode(1U)!=MOTOR_OK);
  assert(!MotorPid_Automatic());
  assert(MotorPort_EnableLatch()==(MOTOR_DEBUG_MODE ? 0U : 1U));
  if(!MotorPid_Calibrated()) {
    command("PID1=1\nRPM1=1500\n","ERR CALIBRATION_REQUIRED");
    command("KP=0.020\nPID1=0\n","OK PID1=0 CTRL=MANUAL");
  }
  puts("PASS PI: shipping calibration lock / NORMAL hardware lock preserved, no implicit start");
#else
  assert(MotorPid_Calibrated());
  testDirectionAndModes(); testFaults(); testPidProtocol(); testTimingAndDerivative(); testModel();
  setup(); mockMs=UINT32_MAX-49U; feedback(mockMs,1500U);
  assert(MotorPid_SetMode(0U)==MOTOR_OK && MotorPid_SetMode(1U)==MOTOR_OK);
  feedback(50U,1500U); MotorPid_Service(1U); assert(MotorPid_Automatic());
  puts("PASS PI: HAL tick wrap");
#endif
  puts("ALL PI TESTS PASSED (real firmware + mock HAL/USB, no physical motor)");
  return 0;
}
