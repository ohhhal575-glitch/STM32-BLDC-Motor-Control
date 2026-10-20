#include <assert.h>
#include <stdio.h>
#include "motor_speed.h"
#include "motor_config.h"
int main(void)
{
  SpeedCaptureState capture;
  Speed_Reset(&capture);
  MotorSpeed_Init();
  Speed_OnEdge(&capture,0U,0U);
  Speed_OnEdge(&capture,10000U,10U);
  MotorSpeed_Update(&capture,10U);
  assert(MOTOR_POLE_PAIRS==4U && MOTOR_PPR==12U);
  assert(Motor_GetFrequency()==10000U && Motor_GetRPM()==500U);
  puts("PASS: configurable 4 pole pairs, 12 PPR, 100Hz -> 500RPM");
  return 0;
}
