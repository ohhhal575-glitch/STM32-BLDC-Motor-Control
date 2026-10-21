#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H
#include <stdint.h>
typedef enum { MOTOR_DISABLED, MOTOR_READY, MOTOR_RUNNING,
  MOTOR_STOPPING, MOTOR_BRAKING, MOTOR_FAULT } MotorState;
typedef enum { MOTOR_OK, MOTOR_PENDING, MOTOR_ERR_RANGE, MOTOR_ERR_HW,
  MOTOR_ERR_STATE, MOTOR_ERR_BRAKE, MOTOR_ERR_DISABLED, MOTOR_ERR_STOP,
  MOTOR_ERR_FAULT, MOTOR_ERR_USB, MOTOR_ERR_MANUAL_STOP,
  MOTOR_ERR_DRIVE_ENABLED, MOTOR_ERR_DEBUG_ONLY, MOTOR_ERR_CALIBRATION,
  MOTOR_ERR_FEEDBACK, MOTOR_ERR_GAIN, MOTOR_ERR_AUTO } MotorResult;
typedef enum { MOTOR_NO_FAULT, MOTOR_FAULT_GPIO, MOTOR_FAULT_TIMER,
  MOTOR_FAULT_NO_SPEED, MOTOR_FAULT_SPEED, MOTOR_FAULT_USB,
  MOTOR_FAULT_STOP_TIMEOUT, MOTOR_FAULT_COMM_OVERFLOW, MOTOR_FAULT_INIT,
  MOTOR_FAULT_PID_CYCLE, MOTOR_FAULT_PID_RANGE } MotorFault;
typedef struct {
  MotorState state;
  MotorFault fault;
  uint8_t pwm, direction, brake, enableAllowed, driveEnabled;
  uint8_t pendingDirection, pendingBrake, stopConfirmed;
  uint8_t debugStopAck; /* 人工声明，仅供 DEBUG；不是独立停转反馈。 */
} MotorData;
void Motor_Init(void);
void Motor_Service(uint8_t usbConnected);
void Motor_RaiseFault(MotorFault fault);
MotorResult Motor_SetPWM(uint32_t duty);
MotorResult Motor_ApplyClosedLoopPWM(uint8_t duty);
/* 协调器内部入口，继续执行原硬件/状态保护，非用户启动捷径。 */
MotorResult Motor_JoinDualRun(uint8_t duty);
MotorResult Motor_ApplyDualPWM(uint8_t duty);
MotorResult Motor_SetDirection(uint32_t reverse);
MotorResult Motor_SetBrake(uint32_t brake);
MotorResult Motor_SetEnable(uint32_t enable);
MotorResult Motor_Start(void);
MotorResult Motor_Stop(void);
MotorResult Motor_ClearFault(void);
MotorResult Motor_ConfirmManualStop(void);
const MotorData *Motor_GetData(void);
const char *Motor_StateName(void);
const char *Motor_FaultName(void);
const char *Motor_ResultName(MotorResult result);
#endif
