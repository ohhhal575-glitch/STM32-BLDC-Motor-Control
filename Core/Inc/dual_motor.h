#ifndef DUAL_MOTOR_H
#define DUAL_MOTOR_H

#include <stdint.h>
#include "motor_control.h"

typedef enum {
  DUAL_SYSTEM_IDLE,
  DUAL_SYSTEM_M2_MANUAL,
  DUAL_SYSTEM_RUNNING,
  DUAL_SYSTEM_FAULT
} DualSystemState;

typedef enum {
  DUAL_FAULT_NONE,
  DUAL_FAULT_M1_SPEED,
  DUAL_FAULT_M2_SPEED,
  DUAL_FAULT_M1_CAPTURE,
  DUAL_FAULT_M2_CAPTURE,
  DUAL_FAULT_M1_PID_CYCLE,
  DUAL_FAULT_M2_PID_CYCLE,
  DUAL_FAULT_RPM_DIFF,
  DUAL_FAULT_USB,
  DUAL_FAULT_GPIO,
  DUAL_FAULT_CONTROL,
  DUAL_FAULT_M1_RANGE,
  DUAL_FAULT_M2_RANGE
} DualFaultCode;

typedef enum {
  DUAL_PID_MANUAL,
  DUAL_PID_TRACKING,
  DUAL_PID_WAIT_SAMPLE,
  DUAL_PID_ACTIVE,
  DUAL_PID_STOPPED,
  DUAL_PID_FEEDBACK_LOST,
  DUAL_PID_CYCLE_TIMEOUT,
  DUAL_PID_USB_LOST
} DualPidState;

typedef struct {
  uint8_t pwm;
  uint8_t direction;
  uint8_t driveEnabled;
  uint8_t brake;
  uint8_t pidAutomatic;
  uint8_t stopConfirmed, debugStopAck;
  MotorFault fault;
  DualPidState pidState;
  float kp, ki, kd;
  float rampRpm, errorRpm, integral, derivative, output;
} DualMotorChannelData;

typedef struct {
  DualSystemState state;
  uint32_t targetRpm;
  uint32_t rpmDiff;
  uint8_t faultSource;
  DualFaultCode faultCode;
  DualMotorChannelData motor[2];
} DualMotorData;

void DualMotor_Init(void);
void DualMotor_Service(uint8_t usbConnected);
void DualMotor_EmergencyOff(void);
/* 原状态机在停止/故障入口同步调用，禁止下一轮主循环再恢复输出。 */
void DualMotor_OnStopRequest(void);
void DualMotor_OnMotor1Fault(MotorFault fault);
MotorResult DualMotor_ConfirmStop2(void);
MotorResult DualMotor_ConfirmBothStop(void);
MotorResult DualMotor_ClearFault(void);
uint8_t DualMotor_Calibrated(void);
uint8_t DualMotor_PidAutomatic(void);
uint8_t DualMotor_OwnsOutputs(void);
MotorResult DualMotor_SetPWM(uint8_t motorIndex, uint32_t duty);
MotorResult DualMotor_StartMotor2(void);
MotorResult DualMotor_StopMotor2(void);
MotorResult DualMotor_StartBoth(void);
MotorResult DualMotor_StopBoth(void);
MotorResult DualMotor_SetTarget(uint32_t rpm);
MotorResult DualMotor_SetPidMode(uint32_t automatic);
MotorResult DualMotor_SetGain(uint8_t motorIndex, uint8_t which, float gain);
const DualMotorData *DualMotor_Get(void);
const char *DualMotor_StateName(void);
const char *DualMotor_FaultName(void);
const char *DualMotor_PidStateName(uint8_t motorIndex);

#endif
