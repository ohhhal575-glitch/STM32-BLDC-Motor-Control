#ifndef MOTOR_PID_H
#define MOTOR_PID_H
#include <stdint.h>
#include "motor_control.h"
typedef enum { PID_MANUAL, PID_TRACKING, PID_WAIT_SAMPLE, PID_ACTIVE,
  PID_STOPPED, PID_FEEDBACK_LOST, PID_CYCLE_TIMEOUT, PID_USB_LOST } MotorPidState;
typedef struct {
  uint8_t automatic;
  MotorPidState state;
  uint32_t targetRpm;
  float rampRpm, errorRpm, kp, ki, kd, integral, derivative, output;
} MotorPidData;
void MotorPid_Init(void);
void MotorPid_Cancel(void);
void MotorPid_Service(uint8_t usbConnected);
uint8_t MotorPid_Calibrated(void);
uint8_t MotorPid_Automatic(void);
uint8_t MotorPid_PWMInRange(uint32_t duty);
MotorResult MotorPid_SetMode(uint32_t automatic);
MotorResult MotorPid_SetTarget(uint32_t rpm);
MotorResult MotorPid_SetGain(uint8_t which, float gain);
const MotorPidData *MotorPid_Get(void);
const char *MotorPid_StateName(void);
#endif
