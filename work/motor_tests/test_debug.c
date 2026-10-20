/* Reuse the existing real CDC/speed test harness, never a physical COM port. */
#define main normal_reference_main
#include "test_motor.c"
#undef main
#include <limits.h>

static void stableUSB(void) { service(0U,1U); service(500U,1U); }
static void testDebugControl(void)
{
  resetAll();
  assert(MOTOR_DEBUG_MODE==1 && MOTOR_HW_VERIFIED==0);
  assert(MotorPort_HardwareVerified()==0 && MotorPort_Healthy());
  assert(MotorPort_EnableLatch()==1 && MotorPort_BrakeIsOutput());
  assert(MotorPort_BrakeLatch()==1 && !(mockGPIOB.ODR & GPIO_PIN_0));
  assert(Motor_GetData()->state==MOTOR_DISABLED && !Motor_GetData()->driveEnabled);
  assert(!Motor_GetData()->debugStopAck && !Motor_GetData()->stopConfirmed);
  command("STATUS\r\n","MODE=DEBUG,EN_GPIO=1,BRK_GPIO=1,DEBUG_STOP_ACK=0");
  assert(strstr(replies,"HW_VERIFIED=0,STOP_CONFIRMED=0"));
  command("HELP\n","CONFIRM_STOP"); assert(strstr(replies,"EN=1/START runs at PWM=100"));
  command("EN=1\n","ERR USB_UNSTABLE");
  stableUSB();
  command("PWM=0\n","OK PWM=0"); assert(mockTim3.CCR1==0 && MotorPort_EnableLatch()==1);
  command("EN=1\n","OK EN=ON DRIVE_EN=1 STATE=RUNNING PWM=100 EN_GPIO=0");
  assert(mockTim3.CCR1==1000 && !Motor_GetData()->stopConfirmed);
  command("PWM=75\n","OK PWM=75"); assert(mockTim3.CCR1==750);
  command("EN=1\n","ERR STATE"); assert(mockTim3.CCR1==750);
  command("DIR=REV\n","ERR DRIVE_ENABLED"); assert(!(mockGPIOB.ODR & GPIO_PIN_0));
  command("FR=1\n","ERR DRIVE_ENABLED");
  command("BRK=1\n","ERR DRIVE_ENABLED"); assert(MotorPort_BrakeLatch()==1);
  command("CONFIRM_STOP\n","ERR DRIVE_ENABLED");
  service(4000U,1U);
  assert(Motor_GetData()->state==MOTOR_RUNNING && MotorSpeed_Get()->valid==0);
  edge(4000000U); edge(4000001U); service(5000U,1U);
  assert(MotorSpeed_Get()->errors && Motor_GetData()->state==MOTOR_RUNNING);
  assert(!Motor_GetData()->stopConfirmed && !Motor_GetData()->debugStopAck);
  command("EN=0\n","OK EN=OFF DRIVE_EN=0 STATE=DISABLED PWM=100 EN_GPIO=1");
  assert(mockTim3.CCR1==1000 && MotorPort_EnableLatch()==1);
  command("DIR=REV\n","ERR MANUAL_STOP_REQUIRED");
  command("BRK=1\n","ERR MANUAL_STOP_REQUIRED");
  service(30000U,1U); assert(Motor_GetData()->state==MOTOR_DISABLED);
  command("CONFIRM_STOP\n","OK CONFIRM_STOP DEBUG_STOP_ACK=1 STOP_CONFIRMED=0 SOURCE=OPERATOR");
  command("DIR=REV\n","OK DIR=REV");
  assert(mockGPIOB.ODR & GPIO_PIN_0); assert(!Motor_GetData()->debugStopAck);
  command("FR=0\n","ERR MANUAL_STOP_REQUIRED");
  command("CONFIRM_STOP\nFR=0\n","OK FR=FWD");
  assert(!(mockGPIOB.ODR & GPIO_PIN_0));
  command("CONFIRM_STOP\nBRK=1\n","OK BRK=ON");
  assert(!MotorPort_BrakeLatch() && Motor_GetData()->brake && !Motor_GetData()->driveEnabled);
  command("EN=1\n","ERR BRAKE_ACTIVE");
  command("STOP\n","OK STOP STATE=DISABLED DRIVE_EN=0 PWM=100 BRK=ON");
  assert(!MotorPort_BrakeLatch());
  command("BRK=0\n","OK BRK=OFF");
  assert(MotorPort_BrakeLatch() && !Motor_GetData()->driveEnabled);
  command("PWM=25\nSTART\n","OK START STATE=RUNNING DRIVE_EN=1 PWM=100 BRK=OFF");
  assert(mockTim3.CCR1==1000);
  command("PWM=50\nSTOP\n","OK STOP STATE=DISABLED DRIVE_EN=0 PWM=100 BRK=OFF");
  assert(MotorPort_EnableLatch()==1 && !Motor_GetData()->stopConfirmed);
  command("DIR=rev\nDIR=REVx\nEN=2\nBRK=-1\nPWM=101\n","ERR");
  assert(MotorPort_EnableLatch()==1 && Motor_GetData()->pwm==100);
  mockGPIOB.ODR &= ~GPIO_PIN_10; /* software/latch disagreement */
  command("CONFIRM_STOP\n","ERR DRIVE_ENABLED");
  command("DIR=REV\n","ERR DRIVE_ENABLED");
  command("EN=0\n","OK EN=OFF");
  puts("PASS DEBUG: default off, explicit enable resets idle PWM, disabled waveform tests, direction/manual acknowledgement, brake, STOP, invalid commands, no fake feedback");
}
static void testDebugFaults(void)
{
  unsigned int i;
  resetAll(); stableUSB(); command("EN=1\n","OK EN=ON");
  service(600U,0U); service(1600U,0U);
  assert(Motor_GetData()->fault==MOTOR_FAULT_USB && MotorPort_EnableLatch()==1);
  service(1700U,1U); service(2200U,1U);
  assert(Motor_GetData()->state==MOTOR_FAULT && !Motor_GetData()->driveEnabled);
  command("EN=0\n","OK EN=OFF DRIVE_EN=0 STATE=FAULT");
  command("CLEAR_FAULT\n","ERR MANUAL_STOP_REQUIRED");
  command("CONFIRM_STOP\nCLEAR_FAULT\n","OK CLEAR_FAULT STATE=DISABLED");
  assert(!Motor_GetData()->debugStopAck && !Motor_GetData()->driveEnabled);
  command("CONFIRM_STOP\n","OK CONFIRM_STOP");
  service(2300U,0U); service(2400U,1U); service(2900U,1U);
  assert(!Motor_GetData()->debugStopAck);
  command("DIR=REV\n","ERR MANUAL_STOP_REQUIRED");
  command("EN=1\n","OK EN=ON");
  Motor_RaiseFault(MOTOR_FAULT_COMM_OVERFLOW);
  assert(MotorPort_EnableLatch()==1 && mockTim3.CCR1==1000);
  command("EN=1\n","ERR FAULT");
  command("STOP\n","OK STOP STATE=FAULT DRIVE_EN=0");
  command("CONFIRM_STOP\nCLEAR_FAULT\n","OK CLEAR_FAULT");
  command("EN=1\n","OK EN=ON");
  Motor_EmergencyOff(); assert(MotorPort_EnableLatch()==1 && mockTim3.CCR1==1000);
  resetAll(); stableUSB(); command("EN=1\n","OK EN=ON");
  mockGPIOB.CRL=0; Motor_Service(1U);
  assert(Motor_GetData()->fault==MOTOR_FAULT_GPIO && MotorPort_EnableLatch()==1);
  command("EN=0\n","ERR FAULT");
  resetAll(); Motor_RaiseFault(MOTOR_FAULT_TIMER);
  assert(Motor_ClearFault()==MOTOR_ERR_FAULT && MotorPort_EnableLatch()==1);
  resetAll(); stableUSB(); command("EN=1\n","OK EN=ON");
  edge(1000000U); edge(1010000U); service(2010U,1U);
  assert(MotorSpeed_Get()->status==SPEED_TIMEOUT && !MotorSpeed_Get()->valid);
  assert(Motor_GetData()->state==MOTOR_RUNNING && !Motor_GetData()->stopConfirmed);
  for(i=0U;i<200U;i++) { receive("PWM=75\n"); }
  CDC_ServiceRx_FS();
  assert(Motor_GetData()->fault==MOTOR_FAULT_COMM_OVERFLOW && MotorPort_EnableLatch()==1);
  puts("PASS DEBUG: USB loss fault, no reconnect restart, acknowledgement invalidation, COMM/GPIO/TIMER faults, emergency disable, clear fault stays off");
}
static void testStatusBounds(void)
{
  char status[MOTOR_STATUS_CAPACITY];
  SpeedCaptureState c={0};
  MotorData *m;
  uint16_t n;
  resetAll();
  c.status=SPEED_NORMAL; c.validPeriod=1; c.haveEdge=1;
  c.periodTicks=100; c.errors=UINT32_MAX; c.sequence=UINT32_MAX;
  MotorSpeed_Update(&c,0);
  m=(MotorData *)Motor_GetData(); m->fault=MOTOR_FAULT_COMM_OVERFLOW;
  n=Motor_FormatStatus(status,sizeof(status),1U);
  assert(n>0 && n<sizeof(status)-1 && strstr(status,"CAP_ERRORS=4294967295"));
  assert(strstr(status,"MODE=DEBUG") && strstr(status,"DEBUG_STOP_ACK=0"));
  printf("PASS DEBUG: status with maximum capture counter fits %u-byte buffer (%u bytes)\n",(unsigned)sizeof(status),n);
}
int main(void)
{
  testFrequency(); testRaces(); testProtocol(); testSpeedLayer(); testTx(); testSpeedConsistency();
  testDebugControl(); testDebugFaults(); testStatusBounds();
  assert(mockPrimask==0);
  puts("ALL DEBUG TESTS PASSED (real modules + mocked HAL/USB; no motor or COM port)");
  return 0;
}
