#include "motor_control.h"
#include "motor_port.h"
#include "motor_speed.h"
#include "motor_config.h"
#include "motor_pid.h"
#include "motor_pid_config.h"
#include "dual_motor.h"
#include "dual_motor_config.h"
#if MOTOR_DEBUG_MODE
#include "motor_debug.h"
#endif
#include <string.h>
static MotorData motor;
#if !MOTOR_DEBUG_MODE
static uint32_t stopStart, runStart, brakeStart, lowSince, usbSince, usbLostSince, runErrors;
static uint8_t lowTracking, usbOnline, usbTracking, usbLostTracking, restartNeedsStop;
#endif
static void DriveOff(void)
{
  MotorPid_Cancel();
  MotorPort_Enable(0U);
  motor.driveEnabled = motor.enableAllowed = 0U;
  motor.debugStopAck = 0U;
  motor.pwm = 100U;
  MotorPort_PWM(100U);
}
void Motor_Init(void)
{
  MotorPid_Init();
  /* CubeMX regeneration may replace the body of MX_GPIO_Init. The USER CODE
   * call to Motor_Init remains, so initialize the adapter if not ready. */
  if (!MotorPort_Healthy()) { MotorPort_GPIOInit(); }
#if MOTOR_DEBUG_MODE
  MotorDebug_Init(&motor);
#else
  memset(&motor, 0, sizeof(motor));
  motor.state = MOTOR_DISABLED;
  motor.brake = 0U; /* EN OFF + released brake: no blind braking on MCU reset. */
  motor.pwm = 100U;
  lowTracking = usbOnline = usbTracking = usbLostTracking = 0U;
  restartNeedsStop = 1U;
  motor.pendingDirection = 2U;
  DriveOff();
  MotorPort_Direction(0U);
  MotorPort_Brake(0U);
#endif
  if (!MotorPort_Healthy()) { Motor_RaiseFault(MOTOR_FAULT_GPIO); }
}
void Motor_RaiseFault(MotorFault fault)
{
  DriveOff();
  DualMotor_OnMotor1Fault(fault);
  if (motor.fault == MOTOR_NO_FAULT) { motor.fault = fault; }
  motor.state = MOTOR_FAULT;
  motor.pendingDirection = 2U;
  motor.pendingBrake = 0U;
  motor.stopConfirmed = 0U;
#if !MOTOR_DEBUG_MODE
  restartNeedsStop = 1U;
#endif
  /* Retain released brake during coast-down: no emergency high-speed brake. */
}
#if !MOTOR_DEBUG_MODE
static void BeginStop(void)
{
  if (motor.state == MOTOR_STOPPING) { return; }
  DriveOff();
  motor.state = MOTOR_STOPPING;
  stopStart = MotorPort_Millis();
  lowTracking = motor.stopConfirmed = 0U;
  restartNeedsStop = 1U;
}
#endif
MotorResult Motor_SetPWM(uint32_t duty)
{
  if (duty > 100U) { return MOTOR_ERR_RANGE; }
  if (DualMotor_Get()->state==DUAL_SYSTEM_FAULT) { return MOTOR_ERR_FAULT; }
  if (MotorPid_Automatic()) { return MOTOR_ERR_AUTO; }
  if (DualMotor_PidAutomatic()) { return MOTOR_ERR_AUTO; }
  if (DualMotor_OwnsOutputs()) { return MOTOR_ERR_DRIVE_ENABLED; }
  if (motor.state == MOTOR_FAULT) { return MOTOR_ERR_FAULT; }
  if ((motor.state == MOTOR_STOPPING) || (motor.state == MOTOR_BRAKING)) { return MOTOR_ERR_STATE; }
  motor.pwm = (uint8_t)duty;
  MotorPort_PWM((uint8_t)duty);
  return MOTOR_OK;
}
MotorResult Motor_ApplyClosedLoopPWM(uint8_t duty)
{
  if (!MotorPid_Automatic() || !MotorPid_Calibrated()) { return MOTOR_ERR_STATE; }
  if (motor.fault!=MOTOR_NO_FAULT || motor.state!=MOTOR_RUNNING ||
      !motor.driveEnabled || motor.brake || !MotorPort_Healthy() ||
      MotorPort_EnableLatch()!=MOTOR_EN_ACTIVE_GPIO) { return MOTOR_ERR_STATE; }
  if (!MotorPid_PWMInRange(duty)) { return MOTOR_ERR_RANGE; }
  motor.pwm=duty; MotorPort_PWM(duty); return MOTOR_OK;
}
MotorResult Motor_SetEnable(uint32_t enable)
{
  if (enable && DualMotor_Get()->state==DUAL_SYSTEM_FAULT) { return MOTOR_ERR_FAULT; }
  if (!enable && DualMotor_OwnsOutputs()) { return Motor_Stop(); }
  if (enable && DualMotor_OwnsOutputs()) { return MOTOR_ERR_DRIVE_ENABLED; }
  if (!enable) { MotorPid_Cancel(); }
#if MOTOR_DEBUG_MODE
  return MotorDebug_Enable(&motor, enable);
#else
  if (enable > 1U) { return MOTOR_ERR_RANGE; }
  if (!enable) {
    if ((motor.state == MOTOR_RUNNING) || (motor.state == MOTOR_STOPPING)) { BeginStop(); return MOTOR_PENDING; }
    MotorPort_Enable(0U);
    motor.driveEnabled = motor.enableAllowed = 0U;
    if (motor.state == MOTOR_READY) { motor.state = MOTOR_DISABLED; }
    return MOTOR_OK;
  }
  if (motor.state == MOTOR_FAULT) { return MOTOR_ERR_FAULT; }
  if (!MotorPort_HardwareVerified()) { return MOTOR_ERR_HW; }
  if (motor.brake) { return MOTOR_ERR_BRAKE; }
  if ((motor.state != MOTOR_DISABLED) && (motor.state != MOTOR_READY)) { return MOTOR_ERR_STATE; }
  if (restartNeedsStop && !motor.stopConfirmed) { return MOTOR_ERR_STOP; }
  motor.enableAllowed = 1U;
  motor.state = MOTOR_READY;
  return MOTOR_OK; /* Physical EN stays OFF until START. */
#endif
}
MotorResult Motor_Start(void)
{
  if (DualMotor_Get()->state==DUAL_SYSTEM_FAULT) { return MOTOR_ERR_FAULT; }
  if (DualMotor_OwnsOutputs()) { return MOTOR_ERR_DRIVE_ENABLED; }
#if MOTOR_DEBUG_MODE
  return MotorDebug_Enable(&motor, 1U); /* 明确人工命令，兼容 START。 */
#else
  if (motor.state == MOTOR_FAULT) { return MOTOR_ERR_FAULT; }
  if (!MotorPort_HardwareVerified()) { return MOTOR_ERR_HW; }
  if (motor.brake) { return MOTOR_ERR_BRAKE; }
  if (!motor.enableAllowed) { return MOTOR_ERR_DISABLED; }
  if (motor.state != MOTOR_READY) { return MOTOR_ERR_STATE; }
  if (!usbOnline || !usbTracking ||
      ((uint32_t)(MotorPort_Millis()-usbSince) < MOTOR_USB_STABLE_MS)) { return MOTOR_ERR_USB; }
  if (restartNeedsStop && !motor.stopConfirmed) { return MOTOR_ERR_STOP; }
  if (!MotorPort_Healthy()) { Motor_RaiseFault(MOTOR_FAULT_GPIO); return MOTOR_ERR_FAULT; }
  MotorPort_PWM(motor.pwm);
  MotorPort_Enable(1U);
  motor.driveEnabled = 1U;
  motor.state = MOTOR_RUNNING;
  motor.stopConfirmed = lowTracking = 0U;
  restartNeedsStop = 1U;
  runStart = MotorPort_Millis();
  runErrors = MotorSpeed_Get()->errors;
  return MOTOR_OK;
#endif
}
MotorResult Motor_Stop(void)
{
  DualMotor_OnStopRequest();
  MotorPid_Cancel();
#if MOTOR_DEBUG_MODE
  return MotorDebug_Stop(&motor);
#else
  if (motor.state == MOTOR_FAULT) { DriveOff(); return MOTOR_ERR_FAULT; }
  if (motor.state == MOTOR_BRAKING) { return MOTOR_OK; }
  BeginStop();
  return MOTOR_PENDING;
#endif
}
MotorResult Motor_SetDirection(uint32_t reverse)
{
  if (DualMotor_OwnsOutputs()) { return MOTOR_ERR_DRIVE_ENABLED; }
#if MOTOR_DEBUG_MODE
  return MotorDebug_Direction(&motor, reverse);
#else
  if (reverse > 1U) { return MOTOR_ERR_RANGE; }
  if (motor.state == MOTOR_FAULT) { return MOTOR_ERR_FAULT; }
  if (!MotorPort_HardwareVerified()) { return MOTOR_ERR_HW; }
  if (motor.state == MOTOR_BRAKING) { return MOTOR_ERR_STATE; }
  if ((motor.state != MOTOR_STOPPING) && (reverse == motor.direction)) { return MOTOR_OK; }
  motor.pendingDirection = (uint8_t)reverse;
  BeginStop();
  return MOTOR_PENDING; /* No GPIO direction change here. */
#endif
}
MotorResult Motor_SetBrake(uint32_t brake)
{
  if (DualMotor_OwnsOutputs()) { return MOTOR_ERR_DRIVE_ENABLED; }
#if MOTOR_DEBUG_MODE
  return MotorDebug_Brake(&motor, brake);
#else
  if (brake > 1U) { return MOTOR_ERR_RANGE; }
  if (motor.state == MOTOR_FAULT) { return MOTOR_ERR_FAULT; }
  if (!MotorPort_HardwareVerified()) { return MOTOR_ERR_HW; }
  if (brake) {
    if ((motor.state == MOTOR_BRAKING) || motor.brake) { return MOTOR_OK; }
    motor.pendingBrake = 1U;
    BeginStop();
    return MOTOR_PENDING; /* Coast via EN first. Never brake directly at speed. */
  }
  if (motor.state == MOTOR_STOPPING) { return MOTOR_ERR_STATE; }
  MotorPort_Enable(0U);
  motor.driveEnabled = motor.enableAllowed = 0U;
  MotorPort_Brake(0U);
  motor.brake = motor.pendingBrake = 0U;
  motor.state = MOTOR_DISABLED;
  return MOTOR_OK; /* Release never restarts. */
#endif
}
void Motor_Service(uint8_t usbConnected)
{
#if MOTOR_DEBUG_MODE
  MotorDebug_Service(&motor, usbConnected);
#else
  uint32_t now = MotorPort_Millis();
  const MotorSpeedData *speed = MotorSpeed_Get();
  uint8_t low = (uint8_t)(MotorPort_IndependentStop() &&
      ((speed->valid && (speed->rpm <= MOTOR_STOP_MAX_RPM) &&
        ((uint32_t)(now-speed->lastPulseMs) <= MOTOR_STOP_FRESH_MS)) ||
       (speed->status == SPEED_TIMEOUT) || (speed->status == SPEED_WAITING)));
  usbOnline = usbConnected;
  if (usbConnected) {
    if (!usbTracking) { usbTracking = 1U; usbSince = now; }
    usbLostTracking = 0U;
  } else {
    usbTracking = 0U;
    if (!usbLostTracking) { usbLostTracking = 1U; usbLostSince = now; }
  }
  if (!MotorPort_Healthy()) { Motor_RaiseFault(MOTOR_FAULT_GPIO); return; }
  if (low) {
    if (!lowTracking) { lowTracking = 1U; lowSince = now; }
    if ((uint32_t)(now-lowSince) >= MOTOR_STOP_HOLD_MS) { motor.stopConfirmed = 1U; }
  } else { lowTracking = motor.stopConfirmed = 0U; }
  if (MOTOR_USB_STOP_ON_LOSS && (motor.state != MOTOR_FAULT) &&
      (motor.driveEnabled || motor.enableAllowed) && usbLostTracking &&
      ((uint32_t)(now-usbLostSince) >= MOTOR_USB_LOSS_MS)) { Motor_RaiseFault(MOTOR_FAULT_USB); return; }
  if (motor.state == MOTOR_RUNNING) {
    if (speed->errors != runErrors) { Motor_RaiseFault(MOTOR_FAULT_SPEED); return; }
    if ((uint32_t)(now-runStart) >= MOTOR_START_FEEDBACK_MS) {
      if (!speed->valid || ((int32_t)(speed->lastPulseMs-runStart) < 0)) {
        Motor_RaiseFault(MOTOR_FAULT_NO_SPEED); return;
      }
    }
  }
  if (motor.state == MOTOR_STOPPING) {
    if (motor.stopConfirmed) {
      uint8_t changedDirection = (uint8_t)(motor.pendingDirection < 2U);
      if (changedDirection) {
        motor.direction = motor.pendingDirection;
        MotorPort_Direction(motor.direction);
        motor.pendingDirection = 2U;
      }
      if (motor.pendingBrake) {
        MotorPort_Brake(1U);
        motor.brake = 1U;
        motor.pendingBrake = 0U;
        motor.state = MOTOR_BRAKING;
        brakeStart = now;
      } else {
        motor.state = changedDirection ? MOTOR_READY : MOTOR_DISABLED;
        motor.enableAllowed = (uint8_t)(changedDirection && !motor.brake);
        if (motor.brake) { motor.state = MOTOR_DISABLED; }
      }
    } else if ((uint32_t)(now-stopStart) >= MOTOR_STOP_TIMEOUT_MS) {
      Motor_RaiseFault(MOTOR_FAULT_STOP_TIMEOUT);
    }
  }
  if ((motor.state == MOTOR_BRAKING) && ((uint32_t)(now-brakeStart) >= MOTOR_BRAKE_SETTLE_MS)) {
    motor.state = MOTOR_DISABLED; /* Brake stays latched ON. */
  }
#endif
}
MotorResult Motor_ClearFault(void)
{
#if MOTOR_DEBUG_MODE
  return MotorDebug_ClearFault(&motor);
#else
  if (motor.state != MOTOR_FAULT) { return MOTOR_ERR_STATE; }
  if (!MotorPort_HardwareVerified()) { return MOTOR_ERR_HW; }
  if ((motor.fault == MOTOR_FAULT_GPIO) || (motor.fault == MOTOR_FAULT_TIMER) ||
      (motor.fault == MOTOR_FAULT_INIT)) { return MOTOR_ERR_FAULT; }
  if (!motor.stopConfirmed) { return MOTOR_ERR_STOP; }
  if (!usbOnline || !usbTracking ||
      ((uint32_t)(MotorPort_Millis()-usbSince) < MOTOR_USB_STABLE_MS)) { return MOTOR_ERR_USB; }
  DriveOff();
  motor.fault = MOTOR_NO_FAULT;
  motor.state = MOTOR_DISABLED;
  return MOTOR_OK; /* Requires separate BRK=0, EN=1, PWM, START. */
#endif
}
MotorResult Motor_ConfirmManualStop(void)
{
#if MOTOR_DEBUG_MODE
  return MotorDebug_ConfirmStop(&motor);
#else
  return MOTOR_ERR_DEBUG_ONLY;
#endif
}
const MotorData *Motor_GetData(void) { return &motor; }
MotorResult Motor_JoinDualRun(uint8_t duty)
{
  if (!MotorPid_PWMInRange(duty)) { return MOTOR_ERR_RANGE; }
  if (!DualMotor_Calibrated() || DualMotor_Get()->state != DUAL_SYSTEM_RUNNING) {
    return MOTOR_ERR_CALIBRATION;
  }
  if (motor.fault != MOTOR_NO_FAULT) { return MOTOR_ERR_FAULT; }
  if (motor.driveEnabled || MotorPid_Automatic() ||
      (motor.state != MOTOR_DISABLED && motor.state != MOTOR_READY)) { return MOTOR_ERR_STATE; }
  if (motor.brake) { return MOTOR_ERR_BRAKE; }
#if !MOTOR_DEBUG_MODE
  if (!MotorPort_HardwareVerified() || !motor.stopConfirmed) { return MOTOR_ERR_STOP; }
#endif
  MotorPid_Cancel();
  motor.direction = DUAL_M1_REVERSE;
  MotorPort_Direction(motor.direction);
  motor.pendingDirection = 2U; motor.pendingBrake = 0U;
  motor.debugStopAck = motor.stopConfirmed = 0U;
  motor.pwm = duty;
  MotorPort_PWM(duty);
  MotorPort_PWMCommit();
  MotorPort_Enable(1U);
  motor.driveEnabled = motor.enableAllowed = 1U;
  motor.state = MOTOR_RUNNING;
#if !MOTOR_DEBUG_MODE
  runStart = MotorPort_Millis(); runErrors = MotorSpeed_Get()->errors;
  restartNeedsStop = 1U; lowTracking = 0U;
#endif
  return MOTOR_OK;
}
MotorResult Motor_ApplyDualPWM(uint8_t duty)
{
  if (!DualMotor_Calibrated() ||
      DualMotor_Get()->state != DUAL_SYSTEM_RUNNING ||
      motor.fault != MOTOR_NO_FAULT || motor.state != MOTOR_RUNNING ||
      !motor.driveEnabled || motor.brake || !MotorPort_Healthy() ||
      !MotorPort_PWMHealthy() || MotorPort_EnableLatch() != MOTOR_EN_ACTIVE_GPIO ||
      !MotorPid_PWMInRange(duty)) { return MOTOR_ERR_STATE; }
  motor.pwm = duty; MotorPort_PWM(duty);
  return MOTOR_OK;
}
const char *Motor_StateName(void)
{
  static const char *const names[] = {"DISABLED","READY","RUNNING","STOPPING","BRAKING","FAULT"};
  return names[motor.state];
}
const char *Motor_FaultName(void)
{
  static const char *const names[] = {"NONE","GPIO","TIMER","NO_SPEED","SPEED_ANOMALY","USB_LOST","STOP_UNCONFIRMED","COMM_OVERFLOW","INIT","PID_CYCLE","PID_RANGE"};
  return names[motor.fault];
}
const char *Motor_ResultName(MotorResult result)
{
  static const char *const names[] = {"OK","PENDING","RANGE","HW_UNVERIFIED","STATE","BRAKE_ACTIVE","EN_DISABLED","STOP_UNCONFIRMED","FAULT","USB_UNSTABLE","MANUAL_STOP_REQUIRED","DRIVE_ENABLED","DEBUG_ONLY","CALIBRATION_REQUIRED","FEEDBACK_INVALID","GAINS_REQUIRED","PID_ACTIVE"};
  return names[result];
}
