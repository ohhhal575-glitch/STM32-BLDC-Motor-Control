#include "motor_config.h"
#if MOTOR_DEBUG_MODE
#include "motor_debug.h"
#include "motor_port.h"
#include <string.h>
static uint32_t usbSince, usbLostSince;
static uint8_t usbOnline, usbTracking, usbLostTracking;

static uint8_t Disabled(const MotorData *m)
{
  return (uint8_t)(!m->driveEnabled && !m->enableAllowed &&
      (MotorPort_EnableLatch() != MOTOR_EN_ACTIVE_GPIO));
}
static uint8_t USBStable(void)
{
  return (uint8_t)(usbOnline && usbTracking &&
      ((uint32_t)(MotorPort_Millis()-usbSince) >= MOTOR_USB_STABLE_MS));
}
static void Off(MotorData *m)
{
  /* 先撤销 EN；停机不盲目施加高速刹车，不把无脉冲当停转。 */
  MotorPort_Enable(0U);
  m->driveEnabled = m->enableAllowed = m->debugStopAck = 0U;
  m->pwm = MOTOR_DEBUG_IDLE_PWM;
  MotorPort_PWM(m->pwm);
}
void MotorDebug_Init(MotorData *m)
{
  memset(m, 0, sizeof(*m));
  m->state = MOTOR_DISABLED;
  m->pendingDirection = 2U;
  usbOnline = usbTracking = usbLostTracking = 0U;
  Off(m);
  MotorPort_Direction(0U);
  MotorPort_Brake(0U); /* EN 已禁用；复位时保留自由滑行，不自动刹车。 */
}
MotorResult MotorDebug_Stop(MotorData *m)
{
  Off(m);
  if (!MotorPort_Healthy()) {
    Motor_RaiseFault(MOTOR_FAULT_GPIO); return MOTOR_ERR_FAULT;
  }
  if (m->state != MOTOR_FAULT) { m->state = MOTOR_DISABLED; }
  return MOTOR_OK; /* 禁用已执行；FAULT 不因此清除。 */
}
MotorResult MotorDebug_Enable(MotorData *m, uint32_t enable)
{
  if (enable > 1U) { return MOTOR_ERR_RANGE; }
  if (!enable) { return MotorDebug_Stop(m); }
  if (m->state == MOTOR_FAULT) { return MOTOR_ERR_FAULT; }
  if (m->brake) { return MOTOR_ERR_BRAKE; }
  if ((m->state != MOTOR_DISABLED) || !Disabled(m)) { return MOTOR_ERR_STATE; }
  if (!USBStable()) { return MOTOR_ERR_USB; }
  if (!MotorPort_Healthy()) {
    Motor_RaiseFault(MOTOR_FAULT_GPIO); return MOTOR_ERR_FAULT;
  }
  /* 丢弃禁用期间的波形测试值，先恢复最小 SV 请求，再人工使能。 */
  m->pwm = MOTOR_DEBUG_IDLE_PWM;
  MotorPort_PWM(m->pwm);
  m->debugStopAck = 0U;
  MotorPort_PWMCommit();
  MotorPort_Enable(1U);
  m->enableAllowed = m->driveEnabled = 1U;
  m->state = MOTOR_RUNNING; /* 仅表示输出请求，不表示实测已转动。 */
  return MOTOR_OK;
}
MotorResult MotorDebug_ConfirmStop(MotorData *m)
{
  if (!Disabled(m)) { return MOTOR_ERR_DRIVE_ENABLED; }
  if (!MotorPort_Healthy()) {
    Motor_RaiseFault(MOTOR_FAULT_GPIO); return MOTOR_ERR_FAULT;
  }
  /* 必须由操作者观察实物后发送；不写正式 stopConfirmed/HW_VERIFIED。 */
  m->debugStopAck = 1U;
  return MOTOR_OK;
}
MotorResult MotorDebug_Direction(MotorData *m, uint32_t reverse)
{
  if (reverse > 1U) { return MOTOR_ERR_RANGE; }
  if (m->state == MOTOR_FAULT) { return MOTOR_ERR_FAULT; }
  if (!Disabled(m)) { return MOTOR_ERR_DRIVE_ENABLED; }
  if (m->state != MOTOR_DISABLED) { return MOTOR_ERR_STATE; }
  if (reverse == m->direction) { return MOTOR_OK; }
  if (!m->debugStopAck) { return MOTOR_ERR_MANUAL_STOP; }
  if (!MotorPort_Healthy()) {
    Motor_RaiseFault(MOTOR_FAULT_GPIO); return MOTOR_ERR_FAULT;
  }
  MotorPort_Direction((uint8_t)reverse);
  m->direction = (uint8_t)reverse;
  m->debugStopAck = 0U; /* 一次人工确认只允许一次变更。 */
  return MOTOR_OK;
}
MotorResult MotorDebug_Brake(MotorData *m, uint32_t brake)
{
  if (brake > 1U) { return MOTOR_ERR_RANGE; }
  if (m->state == MOTOR_FAULT) { return MOTOR_ERR_FAULT; }
  if (!Disabled(m)) { return MOTOR_ERR_DRIVE_ENABLED; }
  if (m->state != MOTOR_DISABLED) { return MOTOR_ERR_STATE; }
  if (brake == m->brake) { return MOTOR_OK; }
  if (brake && !m->debugStopAck) { return MOTOR_ERR_MANUAL_STOP; }
  if (!MotorPort_Healthy()) {
    Motor_RaiseFault(MOTOR_FAULT_GPIO); return MOTOR_ERR_FAULT;
  }
  MotorPort_Brake((uint8_t)brake);
  m->brake = (uint8_t)brake;
  m->debugStopAck = 0U;
  return MOTOR_OK; /* 施加/释放均不使能，刹车保持时拒绝 EN=1。 */
}
void MotorDebug_Service(MotorData *m, uint8_t usbConnected)
{
  uint32_t now = MotorPort_Millis();
  usbOnline = usbConnected;
  if (usbConnected) {
    if (!usbTracking) { usbTracking = 1U; usbSince = now; }
    usbLostTracking = 0U;
  } else {
    usbTracking = 0U;
    m->debugStopAck = 0U;
    if (!usbLostTracking) { usbLostTracking = 1U; usbLostSince = now; }
  }
  if (!MotorPort_Healthy()) { Motor_RaiseFault(MOTOR_FAULT_GPIO); return; }
  if (MOTOR_USB_STOP_ON_LOSS && (m->state != MOTOR_FAULT) &&
      (m->driveEnabled || m->enableAllowed) && usbLostTracking &&
      ((uint32_t)(now-usbLostSince) >= MOTOR_USB_LOSS_MS)) {
    Motor_RaiseFault(MOTOR_FAULT_USB);
  }
  /* SPEED 仅观察：保留测速有效位、超时、捕获错误，不据此推断停转。 */
}
MotorResult MotorDebug_ClearFault(MotorData *m)
{
  if (m->state != MOTOR_FAULT) { return MOTOR_ERR_STATE; }
  if ((m->fault == MOTOR_FAULT_GPIO) || (m->fault == MOTOR_FAULT_TIMER) ||
      (m->fault == MOTOR_FAULT_INIT)) { return MOTOR_ERR_FAULT; }
  if (!Disabled(m)) { return MOTOR_ERR_DRIVE_ENABLED; }
  if (!m->debugStopAck) { return MOTOR_ERR_MANUAL_STOP; }
  if (!USBStable()) { return MOTOR_ERR_USB; }
  if (!MotorPort_Healthy()) { return MOTOR_ERR_FAULT; }
  Off(m);
  m->fault = MOTOR_NO_FAULT;
  m->state = MOTOR_DISABLED;
  return MOTOR_OK; /* 清故障不重启。 */
}
#endif
