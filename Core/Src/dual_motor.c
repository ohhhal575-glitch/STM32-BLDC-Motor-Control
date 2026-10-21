#include "dual_motor.h"
#include "dual_motor_config.h"
#include "motor_config.h"
#include "motor_pid.h"
#include "motor_port.h"
#include "motor_speed.h"
#include <string.h>

typedef struct {
  uint32_t lastMs;
  uint32_t lastSequence;
  uint32_t lastErrors;
  float previousRpm;
  uint8_t firstStep;
} DualPidRuntime;

static DualMotorData dual;
static DualPidRuntime runtime[2];
static uint32_t runStartMs, usbLostMs, diffStartMs, usbSinceMs, targetChangedMs;
static uint32_t stopSince[2];
static uint8_t usbLostTracking, diffTracking, usbOnline, usbTracking, initialized;
static uint8_t stopTracking[2];

static uint8_t USBStable(void)
{
  return (uint8_t)(usbOnline && usbTracking &&
      (uint32_t)(MotorPort_Millis()-usbSinceMs) >= MOTOR_USB_STABLE_MS);
}
static uint8_t BothDisabled(void)
{
  return (uint8_t)(!Motor_GetData()->driveEnabled && !Motor_GetData()->enableAllowed &&
      !dual.motor[1].driveEnabled && MotorPort_EnableLatch() != MOTOR_EN_ACTIVE_GPIO &&
      MotorPort2_EnableLatch() != MOTOR_EN_ACTIVE_GPIO);
}

static float Clamp(float value, float low, float high)
{
  return value < low ? low : (value > high ? high : value);
}

static uint8_t InRange(uint32_t value, uint32_t low, uint32_t high)
{
  return (uint8_t)(value >= low && value <= high);
}

static int DirectionSign(uint8_t index)
{
  return index == 0U ? MOTOR_PID_PWM_DIRECTION : MOTOR2_PWM_DIRECTION;
}

static uint32_t PwmMin(uint8_t index)
{
  return index == 0U ? MOTOR_PID_PWM_MIN : MOTOR2_PWM_MIN;
}

static uint32_t PwmMax(uint8_t index)
{
  return index == 0U ? MOTOR_PID_PWM_MAX : MOTOR2_PWM_MAX;
}

static uint32_t RpmMin(uint8_t index)
{
  return index == 0U ? MOTOR_PID_RPM_MIN : MOTOR2_RPM_MIN;
}

static uint32_t RpmMax(uint8_t index)
{
  return index == 0U ? MOTOR_PID_RPM_MAX : MOTOR2_RPM_MAX;
}

static float Effort(uint8_t index, float pwm)
{
  return DirectionSign(index) > 0 ? pwm : 100.0f - pwm;
}

static float PWMFromEffort(uint8_t index, float effort)
{
  return DirectionSign(index) > 0 ? effort : 100.0f - effort;
}

static uint8_t PWMInRange(uint8_t index, uint32_t duty)
{
  return InRange(duty, PwmMin(index), PwmMax(index));
}

static uint8_t FeedbackOK(uint8_t index, uint32_t now)
{
  const MotorSpeedData *speed = MotorSpeed_GetChannel(index);
  return (uint8_t)(speed->valid && speed->status == SPEED_NORMAL &&
      speed->rpm > 0U && speed->filteredRpm > 0U &&
      (uint32_t)(now - speed->lastPulseMs) <= MOTOR_PID_FRESH_MS);
}

static void CancelPid(uint8_t index, DualPidState state)
{
  DualMotorChannelData *channel = &dual.motor[index];
  channel->pidAutomatic = 0U;
  channel->pidState = state;
  channel->integral = 0.0f;
  channel->derivative = 0.0f;
  channel->errorRpm = 0.0f;
  channel->rampRpm = 0.0f;
  runtime[index].firstStep = 0U;
}

static void DisableOutputs(void)
{
  /* 先撤销两路EN，再清理控制状态；机械停转必须另行确认。 */
  MotorPort_Enable(0U);
  MotorPort2_Enable(0U);
  dual.motor[0].driveEnabled = 0U;
  dual.motor[1].driveEnabled = 0U;
  CancelPid(0U, DUAL_PID_STOPPED);
  CancelPid(1U, DUAL_PID_STOPPED);
  dual.motor[0].debugStopAck = dual.motor[1].debugStopAck = 0U;
  dual.motor[0].pwm = dual.motor[1].pwm = MOTOR_DEBUG_IDLE_PWM;
  MotorPort2_PWM(MOTOR_DEBUG_IDLE_PWM);
}

static void RaiseDualFault(uint8_t source, DualFaultCode code, MotorFault legacy)
{
  DualPidState reason1 = dual.motor[0].pidState;
  DualPidState reason2 = dual.motor[1].pidState;
  DisableOutputs();
  if (dual.faultCode == DUAL_FAULT_NONE) {
    dual.faultSource = source;
    dual.faultCode = code;
  }
  dual.motor[0].pidState = reason1 == DUAL_PID_ACTIVE || reason1 == DUAL_PID_MANUAL ?
      DUAL_PID_STOPPED : reason1;
  dual.motor[1].pidState = reason2 == DUAL_PID_ACTIVE || reason2 == DUAL_PID_MANUAL ?
      DUAL_PID_STOPPED : reason2;
  if (source == 2U) { dual.motor[1].fault = legacy; }
  dual.state = DUAL_SYSTEM_FAULT;
  if (Motor_GetData()->fault == MOTOR_NO_FAULT) {
    Motor_RaiseFault(legacy);
  }
}

void DualMotor_OnStopRequest(void)
{
  if (!initialized) { return; }
  MotorPort2_Enable(0U);
  dual.motor[0].driveEnabled = dual.motor[1].driveEnabled = 0U;
  dual.motor[0].pwm = dual.motor[1].pwm = MOTOR_DEBUG_IDLE_PWM;
  MotorPort2_PWM(MOTOR_DEBUG_IDLE_PWM);
  CancelPid(0U, DUAL_PID_STOPPED);
  CancelPid(1U, DUAL_PID_STOPPED);
  dual.motor[0].debugStopAck = dual.motor[1].debugStopAck = 0U;
  if (dual.state != DUAL_SYSTEM_FAULT) { dual.state = DUAL_SYSTEM_IDLE; }
}
void DualMotor_OnMotor1Fault(MotorFault fault)
{
  uint8_t active;
  if (!initialized) { return; }
  active = DualMotor_OwnsOutputs();
  MotorPort2_Enable(0U);
  if (active) {
    DualFaultCode code = DUAL_FAULT_CONTROL;
    if (fault == MOTOR_FAULT_USB) { code = DUAL_FAULT_USB; }
    if (fault == MOTOR_FAULT_GPIO) { code = DUAL_FAULT_GPIO; }
    if (fault == MOTOR_FAULT_SPEED) { code = DUAL_FAULT_M1_CAPTURE; }
    if (fault == MOTOR_FAULT_NO_SPEED) { code = DUAL_FAULT_M1_SPEED; }
    DisableOutputs();
    dual.faultSource = (fault == MOTOR_FAULT_USB || fault == MOTOR_FAULT_COMM_OVERFLOW) ? 0U : 1U;
    dual.faultCode = code;
    dual.state = DUAL_SYSTEM_FAULT;
  }
}

uint8_t DualMotor_Calibrated(void)
{
  uint8_t motor2 = (uint8_t)(DUAL_MOTOR2_HW_VERIFIED &&
      MOTOR2_PPR_VERIFIED && MOTOR2_PWM_VERIFIED && MOTOR2_RANGE_VERIFIED &&
      (MOTOR2_PWM_DIRECTION == 1 || MOTOR2_PWM_DIRECTION == -1) &&
      MOTOR2_PWM_MIN < MOTOR2_PWM_MAX && MOTOR2_PWM_MAX <= 100U &&
      MOTOR2_RPM_MIN > 0U && MOTOR2_RPM_MIN < MOTOR2_RPM_MAX &&
      MOTOR2_RPM_MAX <= 100000U &&
      (uint64_t)MOTOR2_RPM_MIN * MOTOR2_PPR * MOTOR_PID_FRESH_MS >= 60000U);
  return (uint8_t)(MOTOR_HW_VERIFIED && MotorPid_Calibrated() && motor2 &&
      DUAL_M1_DIRECTION_VERIFIED && DUAL_M2_DIRECTION_VERIFIED &&
      DUAL_M1_REVERSE != DUAL_M2_REVERSE);
}

void DualMotor_Init(void)
{
  memset(&dual, 0, sizeof(dual));
  memset(runtime, 0, sizeof(runtime));
  usbOnline = usbTracking = usbLostTracking = diffTracking = 0U;
  memset(stopTracking, 0, sizeof(stopTracking));
  memset(stopSince, 0, sizeof(stopSince));
  initialized = 1U;
  dual.state = DUAL_SYSTEM_IDLE;
  dual.motor[0].pwm = MOTOR_DEBUG_IDLE_PWM;
  dual.motor[1].pwm = MOTOR_DEBUG_IDLE_PWM;
  dual.motor[0].direction = DUAL_M1_REVERSE;
  dual.motor[1].direction = DUAL_M2_REVERSE;
  dual.motor[0].pidState = DUAL_PID_MANUAL;
  dual.motor[1].pidState = DUAL_PID_MANUAL;
  MotorPort2_GPIOInit();
  MotorPort2_PWM(MOTOR_DEBUG_IDLE_PWM);
  MotorPort2_Direction(DUAL_M2_REVERSE);
  MotorPort2_Brake(0U);
  MotorPort2_Enable(0U);
}

void DualMotor_EmergencyOff(void)
{
  Motor_EmergencyOff();
}

uint8_t DualMotor_PidAutomatic(void)
{
  return (uint8_t)(dual.motor[0].pidAutomatic || dual.motor[1].pidAutomatic);
}

uint8_t DualMotor_OwnsOutputs(void)
{
  return (uint8_t)(dual.state == DUAL_SYSTEM_RUNNING ||
      dual.state == DUAL_SYSTEM_M2_MANUAL);
}

MotorResult DualMotor_SetPWM(uint8_t motorIndex, uint32_t duty)
{
  if (motorIndex > 1U || duty > 100U) { return MOTOR_ERR_RANGE; }
  if (DualMotor_PidAutomatic()) { return MOTOR_ERR_AUTO; }
  if (dual.state == DUAL_SYSTEM_FAULT) { return MOTOR_ERR_FAULT; }
  if (Motor_GetData()->fault != MOTOR_NO_FAULT) { return MOTOR_ERR_FAULT; }
  if (dual.state == DUAL_SYSTEM_RUNNING) {
    if (!PWMInRange(motorIndex,duty)) { return MOTOR_ERR_RANGE; }
    if (motorIndex==0U) {
      MotorResult result=Motor_ApplyDualPWM((uint8_t)duty);
      if (result!=MOTOR_OK) { return result; }
    } else {
      if (!MotorPort2_Healthy() || !MotorPort2_PWMHealthy() ||
          MotorPort2_EnableLatch()!=MOTOR_EN_ACTIVE_GPIO) { return MOTOR_ERR_STATE; }
      MotorPort2_PWM((uint8_t)duty);
    }
    dual.motor[motorIndex].pwm=(uint8_t)duty;
    return MOTOR_OK;
  }
  if (motorIndex == 0U) {
    MotorResult result;
    if (dual.state == DUAL_SYSTEM_M2_MANUAL) { return MOTOR_ERR_DRIVE_ENABLED; }
    result = Motor_SetPWM(duty);
    if (result != MOTOR_OK) { return result; }
  } else {
    MotorPort2_PWM((uint8_t)duty);
  }
  dual.motor[motorIndex].pwm = (uint8_t)duty;
  return MOTOR_OK;
}

MotorResult DualMotor_StartMotor2(void)
{
#if !MOTOR_DEBUG_MODE || !MOTOR2_DEBUG_WIRING_VERIFIED
  return MOTOR_ERR_HW;
#else
  if (dual.state == DUAL_SYSTEM_FAULT) { return MOTOR_ERR_FAULT; }
  if (Motor_GetData()->fault != MOTOR_NO_FAULT) { return MOTOR_ERR_FAULT; }
  if (dual.state != DUAL_SYSTEM_IDLE || !BothDisabled() ||
      Motor_GetData()->state != MOTOR_DISABLED || MotorPid_Automatic()) {
    return MOTOR_ERR_DRIVE_ENABLED;
  }
  if (!USBStable()) { return MOTOR_ERR_USB; }
  if (!dual.motor[1].debugStopAck) { return MOTOR_ERR_MANUAL_STOP; }
  if (!MotorPort2_Healthy()) {
    RaiseDualFault(2U, DUAL_FAULT_GPIO, MOTOR_FAULT_GPIO);
    return MOTOR_ERR_FAULT;
  }
  if (!MotorPort2_PWMHealthy()) { return MOTOR_ERR_STATE; }
  dual.motor[1].pwm = MOTOR_DEBUG_IDLE_PWM;
  MotorPort2_PWM(dual.motor[1].pwm);
  MotorPort2_PWMCommit();
  MotorPort2_Direction(DUAL_M2_REVERSE);
  MotorPort2_Brake(0U);
  MotorPort2_Enable(1U);
  dual.motor[1].driveEnabled = 1U;
  dual.state = DUAL_SYSTEM_M2_MANUAL;
  dual.motor[1].debugStopAck = 0U;
  usbLostTracking = 0U;
  runStartMs = MotorPort_Millis();
  runtime[1].lastErrors = MotorSpeed_GetChannel(1U)->errors;
  return MOTOR_OK;
#endif
}

MotorResult DualMotor_StopMotor2(void)
{
  if (dual.state == DUAL_SYSTEM_RUNNING) { return DualMotor_StopBoth(); }
  MotorPort2_Enable(0U);
  dual.motor[1].driveEnabled = 0U;
  CancelPid(1U, DUAL_PID_STOPPED);
  dual.motor[1].debugStopAck = 0U;
  dual.motor[1].pwm = MOTOR_DEBUG_IDLE_PWM;
  MotorPort2_PWM(MOTOR_DEBUG_IDLE_PWM);
  if (dual.state == DUAL_SYSTEM_M2_MANUAL) { dual.state = DUAL_SYSTEM_IDLE; }
  return dual.state == DUAL_SYSTEM_FAULT ? MOTOR_ERR_FAULT : MOTOR_OK;
}

MotorResult DualMotor_StartBoth(void)
{
  MotorResult result;
  if (dual.state == DUAL_SYSTEM_FAULT || Motor_GetData()->fault != MOTOR_NO_FAULT) {
    return MOTOR_ERR_FAULT;
  }
  if (dual.state != DUAL_SYSTEM_IDLE || !BothDisabled() || MotorPid_Automatic() ||
      (Motor_GetData()->state != MOTOR_DISABLED && Motor_GetData()->state != MOTOR_READY)) {
    return MOTOR_ERR_STATE;
  }
  if (!DualMotor_Calibrated()) { return MOTOR_ERR_CALIBRATION; }
  if (!USBStable()) { return MOTOR_ERR_USB; }
  if (Motor_GetData()->brake || dual.motor[1].brake) { return MOTOR_ERR_BRAKE; }
#if MOTOR_DEBUG_MODE
  if (!Motor_GetData()->debugStopAck || !dual.motor[1].debugStopAck) {
    return MOTOR_ERR_MANUAL_STOP;
  }
#else
  if (!Motor_GetData()->stopConfirmed ||
      !dual.motor[0].stopConfirmed || !dual.motor[1].stopConfirmed) {
    return MOTOR_ERR_STOP;
  }
#endif
  if (!PWMInRange(0U, dual.motor[0].pwm) ||
      !PWMInRange(1U, dual.motor[1].pwm) ||
      !InRange(dual.targetRpm, RpmMin(0U), RpmMax(0U)) ||
      !InRange(dual.targetRpm, RpmMin(1U), RpmMax(1U))) {
    return MOTOR_ERR_RANGE;
  }
  if (!MotorPort_Healthy() || !MotorPort2_Healthy()) {
    RaiseDualFault(0U, DUAL_FAULT_GPIO, MOTOR_FAULT_GPIO);
    return MOTOR_ERR_FAULT;
  }
  if (!MotorPort_PWMHealthy() || !MotorPort2_PWMHealthy()) { return MOTOR_ERR_STATE; }
  MotorPort2_Direction(DUAL_M2_REVERSE);
  MotorPort2_Brake(0U);
  MotorPort2_PWM(dual.motor[1].pwm);
  /* 原M1状态机同步进入RUNNING，后续旧命令/故障不会与双PI抢写CCR。 */
  dual.state = DUAL_SYSTEM_RUNNING;
  result = Motor_JoinDualRun(dual.motor[0].pwm);
  if (result != MOTOR_OK) { dual.state = DUAL_SYSTEM_IDLE; return result; }
  /* TIM3共享预装载更新：M1入口已在EN关闭时一起装载两路CCR。 */
  MotorPort2_Enable(1U);
  if (MotorPort_EnableLatch()!=MOTOR_EN_ACTIVE_GPIO ||
      MotorPort2_EnableLatch()!=MOTOR_EN_ACTIVE_GPIO) {
    RaiseDualFault(0U,DUAL_FAULT_CONTROL,MOTOR_FAULT_GPIO); return MOTOR_ERR_FAULT;
  }
  dual.motor[0].driveEnabled = 1U;
  dual.motor[1].driveEnabled = 1U;
  dual.state = DUAL_SYSTEM_RUNNING;
  dual.motor[0].debugStopAck = dual.motor[1].debugStopAck = 0U;
  dual.motor[0].stopConfirmed = dual.motor[1].stopConfirmed = 0U;
  stopTracking[0] = stopTracking[1] = 0U;
  dual.motor[0].direction = DUAL_M1_REVERSE;
  runStartMs = MotorPort_Millis();
  runtime[0].lastErrors = MotorSpeed_GetChannel(0U)->errors;
  runtime[1].lastErrors = MotorSpeed_GetChannel(1U)->errors;
  usbLostTracking = diffTracking = 0U;
  targetChangedMs = runStartMs;
  return MOTOR_OK;
}

MotorResult DualMotor_StopBoth(void)
{
  DisableOutputs();
  if (dual.state != DUAL_SYSTEM_FAULT) { dual.state = DUAL_SYSTEM_IDLE; }
  /* 原停止联锁照常运行，NORMAL可能返回PENDING，EN已立即撤销。 */
  return Motor_Stop();
}

MotorResult DualMotor_SetTarget(uint32_t rpm)
{
  uint32_t low, high;
  if (rpm == 0U) {
    dual.targetRpm = 0U;
    if (DualMotor_OwnsOutputs()) { return DualMotor_StopBoth(); }
    return MOTOR_OK;
  }
  if (!DualMotor_Calibrated()) { return MOTOR_ERR_CALIBRATION; }
  low = RpmMin(0U) > RpmMin(1U) ? RpmMin(0U) : RpmMin(1U);
  high = RpmMax(0U) < RpmMax(1U) ? RpmMax(0U) : RpmMax(1U);
  if (!InRange(rpm, low, high)) { return MOTOR_ERR_RANGE; }
  if (dual.targetRpm != rpm) {
    targetChangedMs = MotorPort_Millis();
    diffTracking = 0U;
  }
  dual.targetRpm = rpm;
  return MOTOR_OK;
}

MotorResult DualMotor_SetGain(uint8_t motorIndex, uint8_t which, float gain)
{
  DualMotorChannelData *channel;
  if (motorIndex > 1U || which > 2U || !(gain >= 0.0f && gain <= 1.0f)) {
    return MOTOR_ERR_RANGE;
  }
  if (DualMotor_PidAutomatic()) { return MOTOR_ERR_STATE; }
  channel = &dual.motor[motorIndex];
  if (which == 0U) { channel->kp = gain; }
  else if (which == 1U) { channel->ki = gain; }
  else { channel->kd = gain; }
  return MOTOR_OK;
}

MotorResult DualMotor_SetPidMode(uint32_t automatic)
{
  uint8_t index;
  uint32_t now = MotorPort_Millis();
  if (automatic > 1U) { return MOTOR_ERR_RANGE; }
  if (!automatic) {
    CancelPid(0U, DUAL_PID_MANUAL);
    CancelPid(1U, DUAL_PID_MANUAL);
    return MOTOR_OK;
  }
  if (DualMotor_PidAutomatic()) { return MOTOR_OK; }
  if (!DualMotor_Calibrated()) { return MOTOR_ERR_CALIBRATION; }
  if (!USBStable()) { return MOTOR_ERR_USB; }
  if (dual.state != DUAL_SYSTEM_RUNNING ||
      !dual.motor[0].driveEnabled || !dual.motor[1].driveEnabled) {
    return MOTOR_ERR_STATE;
  }
  if (Motor_GetData()->fault != MOTOR_NO_FAULT ||
      !MotorPort_Healthy() || !MotorPort2_Healthy() ||
      MotorPort_EnableLatch() != MOTOR_EN_ACTIVE_GPIO ||
      MotorPort2_EnableLatch() != MOTOR_EN_ACTIVE_GPIO) { return MOTOR_ERR_STATE; }
  for (index = 0U; index < 2U; ++index) {
    const MotorSpeedData *speed = MotorSpeed_GetChannel(index);
    DualMotorChannelData *channel = &dual.motor[index];
    if (!FeedbackOK(index, now)) { return MOTOR_ERR_FEEDBACK; }
    if ((int32_t)(speed->lastPulseMs-runStartMs)<0 ||
        speed->errors!=runtime[index].lastErrors) { return MOTOR_ERR_FEEDBACK; }
    if (!PWMInRange(index, channel->pwm) ||
        !InRange(dual.targetRpm, RpmMin(index), RpmMax(index)) ||
        speed->rpm > RpmMax(index) || speed->filteredRpm > RpmMax(index)) {
      return MOTOR_ERR_RANGE;
    }
    if (channel->kp == 0.0f && channel->ki == 0.0f) {
      return MOTOR_ERR_GAIN;
    }
  }
  for (index = 0U; index < 2U; ++index) {
    const MotorSpeedData *speed = MotorSpeed_GetChannel(index);
    DualMotorChannelData *channel = &dual.motor[index];
    channel->pidAutomatic = 1U;
    channel->pidState = DUAL_PID_TRACKING;
    channel->rampRpm = (float)speed->filteredRpm;
    channel->errorRpm = channel->derivative = 0.0f;
    channel->integral = Effort(index, (float)channel->pwm);
    channel->output = (float)channel->pwm;
    runtime[index].previousRpm = (float)speed->filteredRpm;
    runtime[index].lastMs = now;
    runtime[index].lastSequence = speed->sequence;
    runtime[index].lastErrors = speed->errors;
    runtime[index].firstStep = 1U;
  }
  targetChangedMs = now; diffTracking = 0U;
  return MOTOR_OK;
}

static uint8_t PidStep(uint8_t index, uint8_t usbConnected)
{
  DualMotorChannelData *channel = &dual.motor[index];
  DualPidRuntime *run = &runtime[index];
  const MotorSpeedData *speed = MotorSpeed_GetChannel(index);
  uint32_t now = MotorPort_Millis();
  uint32_t elapsed = (uint32_t)(now - run->lastMs);
  float dt, measured, step, error, low, high, candidate, raw, limited;
  uint8_t duty;
  if (!channel->pidAutomatic) { return 1U; }
  if (!usbConnected) {
    channel->pidState = DUAL_PID_USB_LOST;
    RaiseDualFault(index + 1U, DUAL_FAULT_USB, MOTOR_FAULT_USB);
    return 0U;
  }
  if (elapsed > MOTOR_PID_MAX_GAP_MS) {
    channel->pidState = DUAL_PID_CYCLE_TIMEOUT;
    RaiseDualFault(index + 1U,
        index == 0U ? DUAL_FAULT_M1_PID_CYCLE : DUAL_FAULT_M2_PID_CYCLE,
        MOTOR_FAULT_PID_CYCLE);
    return 0U;
  }
  if (!FeedbackOK(index, now) || speed->errors != run->lastErrors) {
    channel->pidState = DUAL_PID_FEEDBACK_LOST;
    RaiseDualFault(index + 1U,
        index == 0U ? DUAL_FAULT_M1_SPEED : DUAL_FAULT_M2_SPEED,
        MOTOR_FAULT_NO_SPEED);
    return 0U;
  }
  if (speed->rpm > RpmMax(index) || speed->filteredRpm > RpmMax(index)) {
    channel->pidState = DUAL_PID_FEEDBACK_LOST;
    RaiseDualFault(index + 1U,
        index == 0U ? DUAL_FAULT_M1_RANGE : DUAL_FAULT_M2_RANGE, MOTOR_FAULT_PID_RANGE);
    return 0U;
  }
  if (elapsed < MOTOR_PID_PERIOD_MS) { return 1U; }
  if (speed->sequence == run->lastSequence) {
    channel->pidState = DUAL_PID_WAIT_SAMPLE;
    return 1U;
  }
  dt = (float)elapsed / 1000.0f;
  run->lastMs = now;
  run->lastSequence = speed->sequence;
  measured = (float)speed->filteredRpm;
  if (run->firstStep) {
    run->firstStep = 0U;
    run->previousRpm = measured;
    channel->rampRpm = measured;
    channel->integral = Effort(index, (float)channel->pwm);
    channel->pidState = DUAL_PID_TRACKING;
    return 1U;
  }
  step = MOTOR_PID_RAMP_RPM_S * dt;
  channel->rampRpm += Clamp((float)dual.targetRpm - channel->rampRpm, -step, step);
  error = channel->rampRpm - measured;
  channel->errorRpm = error;
  channel->derivative += (dt / (MOTOR_PID_D_FILTER_S + dt)) *
      ((measured - run->previousRpm) / dt - channel->derivative);
  run->previousRpm = measured;
  low = Effort(index, (float)(DirectionSign(index) > 0 ? PwmMin(index) : PwmMax(index)));
  high = Effort(index, (float)(DirectionSign(index) > 0 ? PwmMax(index) : PwmMin(index)));
  low = Clamp(Effort(index, channel->output) - MOTOR_PID_PWM_SLEW_S * dt, low, high);
  high = Clamp(Effort(index, channel->output) + MOTOR_PID_PWM_SLEW_S * dt, low, high);
  candidate = Clamp(channel->integral + channel->ki * error * dt,
                    -MOTOR_PID_INTEGRAL_LIMIT, MOTOR_PID_INTEGRAL_LIMIT);
  raw = channel->kp * error + candidate - channel->kd * channel->derivative;
  limited = Clamp(raw, low, high);
  channel->integral = Clamp(candidate + limited - raw,
                            -MOTOR_PID_INTEGRAL_LIMIT, MOTOR_PID_INTEGRAL_LIMIT);
  channel->output = PWMFromEffort(index, limited);
  duty = (uint8_t)(channel->output + 0.5f);
  if (!PWMInRange(index, duty)) {
    RaiseDualFault(index + 1U, DUAL_FAULT_CONTROL, MOTOR_FAULT_PID_RANGE);
    return 0U;
  }
  channel->pwm = duty;
  if (index == 0U) {
    if (Motor_ApplyDualPWM(duty) != MOTOR_OK) {
      RaiseDualFault(1U, DUAL_FAULT_CONTROL, MOTOR_FAULT_GPIO);
      return 0U;
    }
  }
  else { MotorPort2_PWM(duty); }
  channel->pidState = DUAL_PID_ACTIVE;
  return 1U;
}

void DualMotor_Service(uint8_t usbConnected)
{
  const MotorSpeedData *s1 = MotorSpeed_GetChannel(0U);
  const MotorSpeedData *s2 = MotorSpeed_GetChannel(1U);
  uint32_t now = MotorPort_Millis();
  uint8_t index;
  usbOnline = usbConnected;
  if (usbConnected) {
    if (!usbTracking) { usbTracking = 1U; usbSinceMs = now; }
    usbLostTracking = 0U;
  } else {
    usbTracking = 0U;
    dual.motor[0].debugStopAck = dual.motor[1].debugStopAck = 0U;
  }
  for (index = 0U; index < 2U; ++index) {
    const MotorSpeedData *s = MotorSpeed_GetChannel(index);
    uint8_t independent = index == 0U ? MotorPort_IndependentStop() : MotorPort2_IndependentStop();
    uint8_t low = (uint8_t)(independent && !dual.motor[index].driveEnabled &&
        ((s->valid && s->rpm <= MOTOR_STOP_MAX_RPM &&
          (uint32_t)(now-s->lastPulseMs) <= MOTOR_STOP_FRESH_MS) ||
         s->status == SPEED_TIMEOUT || s->status == SPEED_WAITING));
    if (low) {
      if (!stopTracking[index]) { stopTracking[index] = 1U; stopSince[index] = now; }
      dual.motor[index].stopConfirmed =
          (uint8_t)((uint32_t)(now-stopSince[index]) >= MOTOR_STOP_HOLD_MS);
    } else {
      stopTracking[index] = dual.motor[index].stopConfirmed = 0U;
    }
  }
  dual.rpmDiff = s1->filteredRpm > s2->filteredRpm ?
      s1->filteredRpm - s2->filteredRpm : s2->filteredRpm - s1->filteredRpm;
  if (!DualMotor_OwnsOutputs()) { return; }
  if (Motor_GetData()->fault != MOTOR_NO_FAULT) {
    RaiseDualFault(1U, DUAL_FAULT_CONTROL, Motor_GetData()->fault); return;
  }
  if (!MotorPort2_Healthy() ||
      (dual.state == DUAL_SYSTEM_RUNNING && !MotorPort_Healthy())) {
    RaiseDualFault(0U, DUAL_FAULT_GPIO, MOTOR_FAULT_GPIO);
    return;
  }
  if (!MotorPort2_PWMHealthy() ||
      MotorPort2_EnableLatch() != MOTOR_EN_ACTIVE_GPIO ||
      MotorPort2_DirectionLatch() != DUAL_M2_REVERSE ||
      MotorPort2_BrakeLatch() == MOTOR_BRK_ACTIVE_GPIO ||
      (dual.state == DUAL_SYSTEM_RUNNING &&
       (!Motor_GetData()->driveEnabled || Motor_GetData()->brake ||
        Motor_GetData()->state != MOTOR_RUNNING ||
        MotorPort_BrakeLatch() == MOTOR_BRK_ACTIVE_GPIO ||
        MotorPort_EnableLatch() != MOTOR_EN_ACTIVE_GPIO ||
        MotorPort_DirectionLatch() != DUAL_M1_REVERSE || !MotorPort_PWMHealthy()))) {
    RaiseDualFault(0U, DUAL_FAULT_CONTROL, MOTOR_FAULT_GPIO); return;
  }
  if (!usbConnected) {
    if (!usbLostTracking) { usbLostTracking = 1U; usbLostMs = now; }
    if (DualMotor_PidAutomatic() ||
        (uint32_t)(now - usbLostMs) >= DUAL_USB_LOSS_MS) {
      RaiseDualFault(0U, DUAL_FAULT_USB, MOTOR_FAULT_USB);
      return;
    }
  } else {
    usbLostTracking = 0U;
  }
  if (dual.state == DUAL_SYSTEM_M2_MANUAL) { return; }
  if (s1->errors != runtime[0].lastErrors) {
    RaiseDualFault(1U, DUAL_FAULT_M1_CAPTURE, MOTOR_FAULT_SPEED);
    return;
  }
  if (s2->errors != runtime[1].lastErrors) {
    RaiseDualFault(2U, DUAL_FAULT_M2_CAPTURE, MOTOR_FAULT_SPEED);
    return;
  }
  if ((uint32_t)(now - runStartMs) >= DUAL_START_FEEDBACK_MS) {
    if (!FeedbackOK(0U, now)) {
      RaiseDualFault(1U, DUAL_FAULT_M1_SPEED, MOTOR_FAULT_NO_SPEED);
      return;
    }
    if (!FeedbackOK(1U, now)) {
      RaiseDualFault(2U, DUAL_FAULT_M2_SPEED, MOTOR_FAULT_NO_SPEED);
      return;
    }
  }
  if (!PidStep(0U, usbConnected) || !PidStep(1U, usbConnected)) { return; }
#if DUAL_RPM_DIFF_MONITOR
  if (DualMotor_PidAutomatic() &&
      (uint32_t)(now-runStartMs) >= DUAL_RPM_DIFF_GRACE_MS &&
      (uint32_t)(now-targetChangedMs) >= DUAL_RPM_DIFF_GRACE_MS &&
      dual.motor[0].rampRpm == (float)dual.targetRpm &&
      dual.motor[1].rampRpm == (float)dual.targetRpm &&
      FeedbackOK(0U, now) && FeedbackOK(1U, now) &&
      dual.rpmDiff > DUAL_RPM_DIFF_LIMIT) {
    if (!diffTracking) { diffTracking = 1U; diffStartMs = now; }
    if ((uint32_t)(now - diffStartMs) >= DUAL_RPM_DIFF_HOLD_MS) {
      RaiseDualFault(0U, DUAL_FAULT_RPM_DIFF, MOTOR_FAULT_PID_RANGE);
    }
  } else {
    diffTracking = 0U;
  }
#else
  (void)diffStartMs;
  (void)diffTracking;
  (void)targetChangedMs;
#endif
}

const DualMotorData *DualMotor_Get(void) { return &dual; }

const char *DualMotor_StateName(void)
{
  static const char *const names[] = {"IDLE", "M2_MANUAL", "RUNNING", "FAULT"};
  return names[dual.state];
}

const char *DualMotor_FaultName(void)
{
  static const char *const names[] = {
    "NONE", "M1_SPEED", "M2_SPEED", "M1_CAPTURE", "M2_CAPTURE",
    "M1_PID_CYCLE", "M2_PID_CYCLE", "RPM_DIFF", "USB", "GPIO", "CONTROL", "M1_RANGE", "M2_RANGE"
  };
  return names[dual.faultCode];
}
MotorResult DualMotor_ConfirmStop2(void)
{
#if MOTOR_DEBUG_MODE
  if (!BothDisabled()) { return MOTOR_ERR_DRIVE_ENABLED; }
  if (!USBStable()) { return MOTOR_ERR_USB; }
  dual.motor[1].debugStopAck = 1U;
  return MOTOR_OK;
#else
  return MOTOR_ERR_DEBUG_ONLY;
#endif
}
MotorResult DualMotor_ConfirmBothStop(void)
{
  MotorResult result = DualMotor_ConfirmStop2();
  if (result != MOTOR_OK) { return result; }
  result = Motor_ConfirmManualStop();
  if (result != MOTOR_OK) { dual.motor[1].debugStopAck = 0U; }
  return result;
}
MotorResult DualMotor_ClearFault(void)
{
  MotorResult result;
  if (dual.state != DUAL_SYSTEM_FAULT) { return Motor_ClearFault(); }
  if (!BothDisabled()) { return MOTOR_ERR_DRIVE_ENABLED; }
  if (!USBStable()) { return MOTOR_ERR_USB; }
  if (!MotorPort_Healthy() || !MotorPort2_Healthy()) { return MOTOR_ERR_FAULT; }
  if (Motor_GetData()->fault == MOTOR_FAULT_GPIO ||
      Motor_GetData()->fault == MOTOR_FAULT_TIMER ||
      Motor_GetData()->fault == MOTOR_FAULT_INIT) { return MOTOR_ERR_FAULT; }
#if MOTOR_DEBUG_MODE
  if (!Motor_GetData()->debugStopAck || !dual.motor[1].debugStopAck) { return MOTOR_ERR_MANUAL_STOP; }
#else
  if (!dual.motor[0].stopConfirmed || !dual.motor[1].stopConfirmed) { return MOTOR_ERR_STOP; }
#endif
  result = Motor_ClearFault();
  if (result != MOTOR_OK) { return result; }
  dual.state = DUAL_SYSTEM_IDLE; dual.faultSource = 0U; dual.faultCode = DUAL_FAULT_NONE;
  dual.motor[1].fault = MOTOR_NO_FAULT;
  dual.motor[0].debugStopAck = dual.motor[1].debugStopAck = 0U;
  return MOTOR_OK;
}

const char *DualMotor_PidStateName(uint8_t motorIndex)
{
  static const char *const names[] = {
    "MANUAL", "TRACKING", "WAIT_SAMPLE", "ACTIVE",
    "STOPPED", "FEEDBACK_LOST", "CYCLE_TIMEOUT", "USB_LOST"
  };
  return motorIndex < 2U ? names[dual.motor[motorIndex].pidState] : "INVALID";
}
