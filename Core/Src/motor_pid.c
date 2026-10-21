#include "motor_pid.h"
#include "motor_pid_config.h"
#include "motor_config.h"
#include "motor_speed.h"
#include "motor_port.h"
#include "dual_motor.h"
#include <string.h>

static MotorPidData pid;
static uint32_t lastMs, lastSequence, lastErrors;
static float previousRpm;
static uint8_t firstStep;
static uint8_t InRange(uint32_t x,uint32_t low,uint32_t high)
{ return (uint8_t)(x>=low && x<=high); }
uint8_t MotorPid_PWMInRange(uint32_t duty)
{ return InRange(duty,MOTOR_PID_PWM_MIN,MOTOR_PID_PWM_MAX); }
static float Clamp(float x, float low, float high)
{ return x < low ? low : (x > high ? high : x); }
static float Effort(float pwm)
{ return MOTOR_PID_PWM_DIRECTION > 0 ? pwm : 100.0f-pwm; }
static float PWM(float effort)
{ return MOTOR_PID_PWM_DIRECTION > 0 ? effort : 100.0f-effort; }
static uint8_t FeedbackOK(uint32_t now)
{
  const MotorSpeedData *s=MotorSpeed_Get();
  return (uint8_t)(s->valid && s->status==SPEED_NORMAL && s->rpm>0U &&
      s->filteredRpm>0U && (uint32_t)(now-s->lastPulseMs)<=MOTOR_PID_FRESH_MS);
}
uint8_t MotorPid_Calibrated(void)
{
  return (uint8_t)(MOTOR_PID_PPR_VERIFIED && MOTOR_PID_PWM_VERIFIED &&
      MOTOR_PID_RANGE_VERIFIED &&
      (MOTOR_PID_PWM_DIRECTION==1 || MOTOR_PID_PWM_DIRECTION==-1) &&
      MOTOR_PID_PWM_MIN<MOTOR_PID_PWM_MAX && MOTOR_PID_PWM_MAX<=100U &&
      MOTOR_PID_RPM_MIN>0U && MOTOR_PID_RPM_MIN<MOTOR_PID_RPM_MAX &&
      MOTOR_PID_RPM_MAX<=100000U &&
      (uint64_t)MOTOR_PID_RPM_MIN*MOTOR_PPR*MOTOR_PID_FRESH_MS>=60000U);
}
void MotorPid_Init(void)
{
  memset(&pid,0,sizeof(pid));
  pid.state=PID_MANUAL;
  lastMs=lastSequence=lastErrors=0U;
  previousRpm=0.0f; firstStep=0U;
}
void MotorPid_Cancel(void)
{
  if (pid.automatic) { pid.state=PID_STOPPED; }
  pid.automatic=0U;
  pid.integral=pid.derivative=pid.errorRpm=pid.rampRpm=0.0f;
  firstStep=0U;
}
uint8_t MotorPid_Automatic(void) { return pid.automatic; }
MotorResult MotorPid_SetMode(uint32_t automatic)
{
  const MotorData *m=Motor_GetData();
  const MotorSpeedData *s=MotorSpeed_Get();
  if (automatic>1U) { return MOTOR_ERR_RANGE; }
  if (automatic && DualMotor_OwnsOutputs()) { return MOTOR_ERR_STATE; }
  if (!automatic) {
    MotorPid_Cancel(); pid.state=PID_MANUAL; return MOTOR_OK;
  }
  if (pid.automatic) { return MOTOR_OK; }
  if (!MotorPid_Calibrated()) { return MOTOR_ERR_CALIBRATION; }
  if (m->fault!=MOTOR_NO_FAULT) { return MOTOR_ERR_FAULT; }
  if (!m->driveEnabled || m->state!=MOTOR_RUNNING || m->brake ||
      MotorPort_EnableLatch()!=MOTOR_EN_ACTIVE_GPIO || !MotorPort_Healthy()) { return MOTOR_ERR_STATE; }
  if (!FeedbackOK(MotorPort_Millis())) { return MOTOR_ERR_FEEDBACK; }
  if (s->rpm>MOTOR_PID_RPM_MAX || s->filteredRpm>MOTOR_PID_RPM_MAX ||
      !MotorPid_PWMInRange(m->pwm) ||
      !InRange(pid.targetRpm,MOTOR_PID_RPM_MIN,MOTOR_PID_RPM_MAX)) { return MOTOR_ERR_RANGE; }
  if (pid.kp==0.0f && pid.ki==0.0f) { return MOTOR_ERR_GAIN; }
  /* 从当前手动输出/测量值接管；命令自身不写CCR，不使能。 */
  pid.automatic=1U; pid.state=PID_TRACKING;
  pid.rampRpm=(float)s->filteredRpm; pid.errorRpm=pid.derivative=0.0f;
  pid.integral=Effort((float)m->pwm); pid.output=(float)m->pwm;
  previousRpm=(float)s->filteredRpm;
  lastMs=MotorPort_Millis(); lastSequence=s->sequence; lastErrors=s->errors;
  firstStep=1U;
  return MOTOR_OK;
}
MotorResult MotorPid_SetTarget(uint32_t rpm)
{
  if (!rpm) {
    pid.targetRpm=0U;
    if (pid.automatic) { return Motor_Stop(); }
    return MOTOR_OK;
  }
  if (!MotorPid_Calibrated()) { return MOTOR_ERR_CALIBRATION; }
  if (!InRange(rpm,MOTOR_PID_RPM_MIN,MOTOR_PID_RPM_MAX)) { return MOTOR_ERR_RANGE; }
  pid.targetRpm=rpm;
  return MOTOR_OK;
}
MotorResult MotorPid_SetGain(uint8_t which, float gain)
{
  if (which>2U || !(gain>=0.0f && gain<=1.0f)) { return MOTOR_ERR_RANGE; }
  if (pid.automatic) { return MOTOR_ERR_STATE; }
  if (which==0U) { pid.kp=gain; }
  else if (which==1U) { pid.ki=gain; }
  else { pid.kd=gain; }
  return MOTOR_OK;
}
static void Trip(MotorPidState reason, MotorFault fault)
{
  Motor_RaiseFault(fault); /* 原状态机撤销EN，PID不得自行重启。 */
  pid.state=reason;
}
void MotorPid_Service(uint8_t usbConnected)
{
  const MotorData *m=Motor_GetData();
  const MotorSpeedData *s=MotorSpeed_Get();
  uint32_t now=MotorPort_Millis(), elapsed=(uint32_t)(now-lastMs);
  float dt, measured, step, error, low, high, candidate, raw, limited, actual;
  uint8_t duty;
  if (!pid.automatic) { return; }
  if (m->fault!=MOTOR_NO_FAULT || !m->driveEnabled || m->state!=MOTOR_RUNNING || m->brake) {
    MotorPid_Cancel(); return;
  }
  if (!MotorPort_Healthy() || MotorPort_EnableLatch()!=MOTOR_EN_ACTIVE_GPIO) {
    Trip(PID_STOPPED,MOTOR_FAULT_GPIO); return;
  }
  if (!usbConnected) { Trip(PID_USB_LOST,MOTOR_FAULT_USB); return; }
  if (elapsed>MOTOR_PID_MAX_GAP_MS) { Trip(PID_CYCLE_TIMEOUT,MOTOR_FAULT_PID_CYCLE); return; }
  if (!FeedbackOK(now) || s->errors!=lastErrors) {
    Trip(PID_FEEDBACK_LOST,MOTOR_FAULT_NO_SPEED); return;
  }
  if (s->rpm>MOTOR_PID_RPM_MAX || s->filteredRpm>MOTOR_PID_RPM_MAX) {
    Trip(PID_FEEDBACK_LOST,MOTOR_FAULT_PID_RANGE); return;
  }
  if (elapsed<MOTOR_PID_PERIOD_MS) { return; }
  if (s->sequence==lastSequence) {
    pid.state=PID_WAIT_SAMPLE; return; /* 无新脉冲：保持输出和积分，绝不使用伪零。 */
  }
  dt=(float)elapsed/1000.0f;
  lastMs=now; lastSequence=s->sequence;
  measured=(float)s->filteredRpm;
  if (firstStep) {
    firstStep=0U; previousRpm=measured; pid.rampRpm=measured;
    pid.integral=Effort((float)m->pwm); pid.state=PID_TRACKING; return;
  }
  step=MOTOR_PID_RAMP_RPM_S*dt;
  pid.rampRpm+=Clamp((float)pid.targetRpm-pid.rampRpm,-step,step);
  error=pid.rampRpm-measured; pid.errorRpm=error;
  /* 微分作用于测量，避免目标阶跃冲击；默认Kd=0。 */
  pid.derivative+=(dt/(MOTOR_PID_D_FILTER_S+dt))*((measured-previousRpm)/dt-pid.derivative);
  previousRpm=measured;
  low=Effort((float)(MOTOR_PID_PWM_DIRECTION>0 ? MOTOR_PID_PWM_MIN : MOTOR_PID_PWM_MAX));
  high=Effort((float)(MOTOR_PID_PWM_DIRECTION>0 ? MOTOR_PID_PWM_MAX : MOTOR_PID_PWM_MIN));
  low=Clamp(Effort(pid.output)-MOTOR_PID_PWM_SLEW_S*dt,low,high);
  high=Clamp(Effort(pid.output)+MOTOR_PID_PWM_SLEW_S*dt,low,high);
  candidate=Clamp(pid.integral+pid.ki*error*dt,-MOTOR_PID_INTEGRAL_LIMIT,MOTOR_PID_INTEGRAL_LIMIT);
  raw=pid.kp*error+candidate-pid.kd*pid.derivative;
  /* 回算实际限幅输出，绝对限幅及斜率限幅时均防止积分积累。 */
  limited=Clamp(raw,low,high);
  pid.integral=Clamp(candidate+limited-raw,-MOTOR_PID_INTEGRAL_LIMIT,MOTOR_PID_INTEGRAL_LIMIT);
  pid.output=PWM(limited);
  /* 硬件只有整数百分比；斜率以连续内部输出积累，避免小步进被量化吃掉。 */
  actual=pid.output;
  duty=(uint8_t)(actual+0.5f);
  if (Motor_ApplyClosedLoopPWM(duty)!=MOTOR_OK) { Trip(PID_STOPPED,MOTOR_FAULT_GPIO); return; }
  pid.state=PID_ACTIVE;
}
const MotorPidData *MotorPid_Get(void) { return &pid; }
const char *MotorPid_StateName(void)
{
  static const char *const names[]={"MANUAL","TRACKING","WAIT_SAMPLE","ACTIVE","STOPPED","FEEDBACK_LOST","CYCLE_TIMEOUT","USB_LOST"};
  return names[pid.state];
}
