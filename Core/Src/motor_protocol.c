#include "motor_protocol.h"
#include "motor_control.h"
#include "motor_speed.h"
#include "motor_config.h"
#include "motor_port.h"
#include "motor_pid.h"
#include "motor_pid_config.h"
#include "dual_motor.h"
#include "dual_motor_config.h"
#include <string.h>
#include <stdio.h>
uint16_t Motor_FormatStatus(char *buffer, uint16_t capacity, uint8_t query)
{
  const MotorData *m = Motor_GetData();
  const MotorSpeedData *s = MotorSpeed_Get();
  const MotorSpeedData *s2 = MotorSpeed_GetChannel(1U);
  const DualMotorData *d = DualMotor_Get();
  int n = snprintf(buffer, capacity,
    "%sFREQ=%lu.%02lu,RPM=%lu,FREQ_AVG=%lu.%02lu,RPM_AVG=%lu,PWM=%u,DIR=%s,BRK=%s,EN=%s,DRIVE_EN=%u,STATE=%s,SPEED_VALID=%u,SPEED_STATUS=%s,FAULT=%s,HW_VERIFIED=%u,STOP_CONFIRMED=%u,CAP_ERRORS=%lu,MODE=%s,EN_GPIO=%u,BRK_GPIO=%s,DEBUG_STOP_ACK=%u\r\n",
    query ? "OK STATUS " : "",
    (unsigned long)(s->frequencyCentiHz/100U), (unsigned long)(s->frequencyCentiHz%100U),
    (unsigned long)s->rpm, (unsigned long)(s->filteredCentiHz/100U),
    (unsigned long)(s->filteredCentiHz%100U), (unsigned long)s->filteredRpm,
    m->pwm, m->direction ? "REV" : "FWD",
    (MOTOR_HW_VERIFIED || MOTOR_DEBUG_MODE) ? (m->brake ? "ON" : "OFF") : "UNKNOWN",
    m->enableAllowed ? "ON" : "OFF", m->driveEnabled, Motor_StateName(), s->valid,
    MotorSpeed_StatusName(s->status), Motor_FaultName(), MOTOR_HW_VERIFIED,
    m->stopConfirmed, (unsigned long)s->errors,
    MOTOR_DEBUG_MODE ? "DEBUG" : "NORMAL", MotorPort_EnableLatch(),
    MotorPort_BrakeIsOutput() ? (MotorPort_BrakeLatch() ? "1" : "0") : "INPUT",
    m->debugStopAck);
  if (n>1 && (unsigned int)n<capacity) {
    const MotorPidData *p=MotorPid_Get();
    uint8_t dualContext=(uint8_t)(d->state==DUAL_SYSTEM_RUNNING || d->state==DUAL_SYSTEM_FAULT);
    unsigned long kp=(unsigned long)((dualContext ? d->motor[0].kp : p->kp)*1000.0f+0.5f);
    unsigned long ki=(unsigned long)((dualContext ? d->motor[0].ki : p->ki)*1000.0f+0.5f);
    unsigned long kd=(unsigned long)((dualContext ? d->motor[0].kd : p->kd)*1000.0f+0.5f);
    int extra=snprintf(buffer+n-2,capacity-(unsigned int)n+2U,
      ",CTRL=%s,SINGLE_TARGET_RPM=%lu,RAMP_RPM=%lu,ERROR_RPM=%ld,KP=%lu.%03lu,KI=%lu.%03lu,KD=%lu.%03lu,PID_STATE=%s,M1_PID_CAL=%u,PPR=%u,PPR_VERIFIED=%u\r\n",
      (p->automatic || DualMotor_PidAutomatic()) ? "PID" : "MANUAL",(unsigned long)p->targetRpm,
      (unsigned long)(dualContext ? d->motor[0].rampRpm : p->rampRpm),
      (long)(dualContext ? d->motor[0].errorRpm : p->errorRpm),
      kp/1000U,kp%1000U,ki/1000U,ki%1000U,
      kd/1000U,kd%1000U,dualContext ? DualMotor_PidStateName(0U) : MotorPid_StateName(),
      MotorPid_Calibrated(),(unsigned int)MOTOR_PPR,MOTOR_PID_PPR_VERIFIED);
    if (extra>0 && (unsigned int)extra<capacity-(unsigned int)n+2U) {
      unsigned int used=(unsigned int)(n-2+extra);
      const char *m1State=Motor_StateName();
      const char *m2State=(d->state==DUAL_SYSTEM_RUNNING) ? "RUNNING" :
          (d->state==DUAL_SYSTEM_M2_MANUAL ? "RUNNING" :
          (d->state==DUAL_SYSTEM_FAULT ? "FAULT" : "DISABLED"));
      int dualExtra=snprintf(buffer+used-2U,capacity-used+2U,
        ",SYSTEM_STATE=%s,TARGET_RPM=%lu,M1_STATE=%s,M1_RPM=%lu,M1_RPM_AVG=%lu,M1_PWM=%u,M1_SPEED_VALID=%u,M1_CAP_ERRORS=%lu,M1_PID_STATE=%s,M2_STATE=%s,M2_RPM=%lu,M2_RPM_AVG=%lu,M2_PWM=%u,M2_SPEED_VALID=%u,M2_CAP_ERRORS=%lu,M2_PID_STATE=%s,RPM_DIFF=%lu,FAULT_SOURCE=%u,FAULT_CODE=%s,PID_CAL=%u,DEBUG_MODE=%u,M2_EN_GPIO=%u,M2_DIR_GPIO=%u,M2_PPR=%u,M2_PPR_VERIFIED=%u,M2_SPEED_STATUS=%s,M1_DRIVE_EN=%u,M2_DRIVE_EN=%u,M2_HW_VERIFIED=%u,M2_WIRING=%u,M2_STOP_CONFIRMED=%u,M2_STOP_ACK=%u,DIFF_VALID=%u\r\n",
        DualMotor_StateName(),(unsigned long)d->targetRpm,m1State,
        (unsigned long)s->rpm,(unsigned long)s->filteredRpm,
        d->state==DUAL_SYSTEM_RUNNING ? d->motor[0].pwm : m->pwm,
        s->valid,(unsigned long)s->errors,
        d->state==DUAL_SYSTEM_RUNNING || d->state==DUAL_SYSTEM_FAULT ?
        DualMotor_PidStateName(0U) : MotorPid_StateName(),m2State,
        (unsigned long)s2->rpm,(unsigned long)s2->filteredRpm,d->motor[1].pwm,
        s2->valid,(unsigned long)s2->errors,DualMotor_PidStateName(1U),
        (unsigned long)d->rpmDiff,d->faultSource,DualMotor_FaultName(),
        DualMotor_Calibrated(),MOTOR_DEBUG_MODE,MotorPort2_EnableLatch(),
        MotorPort2_DirectionLatch(),(unsigned int)MOTOR2_PPR,MOTOR2_PPR_VERIFIED,
        MotorSpeed_StatusName(s2->status),m->driveEnabled,d->motor[1].driveEnabled,
        DUAL_MOTOR2_HW_VERIFIED,MOTOR2_DEBUG_WIRING_VERIFIED,d->motor[1].stopConfirmed,
        d->motor[1].debugStopAck,(unsigned int)(s->valid && s2->valid));
      if (dualExtra>0 && (unsigned int)dualExtra<capacity-used+2U) {
        return (uint16_t)(used-2U+(unsigned int)dualExtra);
      }
    }
  }
  return 0U;
}
static uint8_t Equals(const uint8_t *line, uint16_t length, const char *text)
{ return (uint8_t)((strlen(text) == length) && (memcmp(line,text,length) == 0)); }
static uint16_t ReplyText(char *buffer, uint16_t capacity, const char *text)
{
  int n = snprintf(buffer, capacity, "%s\r\n", text);
  return (n > 0 && (unsigned int)n < capacity) ? (uint16_t)n : 0U;
}
/* 严格十进制解析，拒绝符号、指数、NaN及尾随字符。增益分辨率0.001。 */
static uint8_t ParseNumber(const uint8_t *text, uint16_t n, uint8_t decimal, uint32_t *value)
{
  uint16_t i; uint8_t dot=0U, digits=0U, fraction=0U; uint32_t whole=0U, frac=0U;
  for (i=0U;i<n;++i) {
    uint8_t c=text[i];
    if (decimal && c=='.' && !dot && digits) { dot=1U; continue; }
    if (c<'0' || c>'9') { return 0U; }
    if (!dot) { if (++digits>6U) { return 0U; } whole=whole*10U+(uint32_t)(c-'0'); }
    else { if (++fraction>3U) { return 0U; } frac=frac*10U+(uint32_t)(c-'0'); }
  }
  if (!digits || (dot && !fraction)) { return 0U; }
  if (decimal) {
    while (fraction<3U) { frac*=10U; fraction++; }
    *value=whole*1000U+frac;
  } else { *value=whole; }
  return 1U;
}
static uint16_t PIDCommand(const uint8_t *line,uint16_t length,char *reply,uint16_t capacity,uint8_t *handled)
{
  uint16_t offset=0U; uint8_t gain=0U; uint32_t value=0U; MotorResult result;
  const char *name=""; int n;
  *handled=1U;
  if (length>=4U && memcmp(line,"PID=",4U)==0) { name="PID"; offset=4U; }
  else if (length>=4U && memcmp(line,"RPM=",4U)==0) { name="RPM"; offset=4U; }
  else if (length>=5U && memcmp(line,"PID1=",5U)==0) { name="PID1"; offset=5U; }
  else if (length>=5U && memcmp(line,"RPM1=",5U)==0) { name="RPM1"; offset=5U; }
  else if (length>=3U && memcmp(line,"KP=",3U)==0) { name="KP"; offset=3U; gain=1U; }
  else if (length>=3U && memcmp(line,"KI=",3U)==0) { name="KI"; offset=3U; gain=1U; }
  else if (length>=3U && memcmp(line,"KD=",3U)==0) { name="KD"; offset=3U; gain=1U; }
  else { *handled=0U; return 0U; }
  if (!ParseNumber(line+offset,(uint16_t)(length-offset),gain,&value)) { return ReplyText(reply,capacity,"ERR INVALID_VALUE"); }
  if (strcmp(name,"PID")==0) {
    if (length-offset!=1U) { return ReplyText(reply,capacity,"ERR RANGE"); }
    result=DualMotor_SetPidMode(value);
    if (!value) { (void)MotorPid_SetMode(0U); }
  } else if (strcmp(name,"RPM")==0) {
    result=DualMotor_SetTarget(value);
    if (!value && MotorPid_Automatic()) { (void)MotorPid_SetTarget(0U); }
  } else if (strcmp(name,"PID1")==0) {
    if (length-offset!=1U) { return ReplyText(reply,capacity,"ERR RANGE"); }
    result=MotorPid_SetMode(value);
  } else if (strcmp(name,"RPM1")==0) {
    result=DualMotor_OwnsOutputs() ? MOTOR_ERR_STATE : MotorPid_SetTarget(value);
  }
  else {
    uint8_t which=(uint8_t)(name[1]=='P' ? 0U : (name[1]=='I' ? 1U : 2U));
    result=DualMotor_PidAutomatic() ? MOTOR_ERR_STATE : MotorPid_SetGain(which,(float)value/1000.0f);
    if (result==MOTOR_OK) { result=DualMotor_SetGain(0U,which,(float)value/1000.0f); }
  }
  if (result!=MOTOR_OK && result!=MOTOR_PENDING) { n=snprintf(reply,capacity,"ERR %s CMD=%s\r\n",Motor_ResultName(result),name); }
  else if (gain) { n=snprintf(reply,capacity,"OK %s=%lu.%03lu\r\n",name,(unsigned long)(value/1000U),(unsigned long)(value%1000U)); }
  else { n=snprintf(reply,capacity,"OK %s=%lu CTRL=%s\r\n",name,(unsigned long)value,
      (MotorPid_Automatic() || DualMotor_PidAutomatic()) ? "PID" : "MANUAL"); }
  return (n>0 && (unsigned int)n<capacity) ? (uint16_t)n : 0U;
}
uint16_t Motor_ExecuteCommand(const uint8_t *line, uint16_t length, char *reply, uint16_t capacity)
{
  uint32_t value = 0U;
  uint16_t i, offset = 0U;
  MotorResult result;
  const char *name = "";
  int n;
  uint16_t pidReply;
  uint8_t handled;
  if (Equals(line,length,"STOP_BOTH")) {
    (void)DualMotor_StopBoth();
    n=snprintf(reply,capacity,"OK STOP_BOTH SYSTEM_STATE=%s M1=%s M2_EN_GPIO=%u\r\n",
        DualMotor_StateName(),Motor_StateName(),MotorPort2_EnableLatch());
    return (n>0 && (unsigned int)n<capacity) ? (uint16_t)n : 0U;
  }
  if (Equals(line,length,"STOP")) {
    result=Motor_Stop();
    (void)DualMotor_StopMotor2();
    if (result==MOTOR_PENDING) {
      n=snprintf(reply,capacity,"OK STOP=PENDING STATE=STOPPING DRIVE_EN=0\r\n");
    } else if (MOTOR_DEBUG_MODE) {
      n=snprintf(reply,capacity,
          "OK STOP STATE=%s DRIVE_EN=%u PWM=%u BRK=%s\r\n",
          Motor_StateName(),Motor_GetData()->driveEnabled,Motor_GetData()->pwm,
          Motor_GetData()->brake ? "ON" : "OFF");
    } else if (result!=MOTOR_OK) {
      n=snprintf(reply,capacity,"ERR %s CMD=STOP\r\n",Motor_ResultName(result));
    } else {
      n=snprintf(reply,capacity,"OK STOP STATE=%s\r\n",Motor_StateName());
    }
    return (n>0 && (unsigned int)n<capacity) ? (uint16_t)n : 0U;
  }
  if (Equals(line,length,"START_BOTH")) {
    result=DualMotor_StartBoth();
    if (result!=MOTOR_OK) {
      n=snprintf(reply,capacity,"ERR %s CMD=START_BOTH\r\n",Motor_ResultName(result));
    } else {
      n=snprintf(reply,capacity,"OK START_BOTH SYSTEM_STATE=%s\r\n",DualMotor_StateName());
    }
    return (n>0 && (unsigned int)n<capacity) ? (uint16_t)n : 0U;
  }
  if (Equals(line,length,"START2") || Equals(line,length,"STOP2")) {
    result=Equals(line,length,"START2") ? DualMotor_StartMotor2() : DualMotor_StopMotor2();
    if (result!=MOTOR_OK) {
      n=snprintf(reply,capacity,"ERR %s CMD=%s\r\n",Motor_ResultName(result),
          Equals(line,length,"START2") ? "START2" : "STOP2");
    } else {
      n=snprintf(reply,capacity,"OK %s SYSTEM_STATE=%s M2_PWM=%u\r\n",
          Equals(line,length,"START2") ? "START2" : "STOP2",
          DualMotor_StateName(),DualMotor_Get()->motor[1].pwm);
    }
    return (n>0 && (unsigned int)n<capacity) ? (uint16_t)n : 0U;
  }
  if (Equals(line,length,"START1") || Equals(line,length,"STOP1")) {
    result=Equals(line,length,"START1") ? Motor_Start() : Motor_Stop();
    if (result!=MOTOR_OK && result!=MOTOR_PENDING) {
      n=snprintf(reply,capacity,"ERR %s CMD=%s\r\n",Motor_ResultName(result),
          Equals(line,length,"START1") ? "START1" : "STOP1");
    } else {
      n=snprintf(reply,capacity,"OK %s STATE=%s\r\n",
          Equals(line,length,"START1") ? "START1" : "STOP1",Motor_StateName());
    }
    return (n>0 && (unsigned int)n<capacity) ? (uint16_t)n : 0U;
  }
  if (Equals(line,length,"CONFIRM_STOP2") || Equals(line,length,"CONFIRM_BOTH_STOP") ||
      Equals(line,length,"CLEAR_BOTH_FAULT")) {
    result=Equals(line,length,"CONFIRM_STOP2") ? DualMotor_ConfirmStop2() :
        (Equals(line,length,"CONFIRM_BOTH_STOP") ? DualMotor_ConfirmBothStop() : DualMotor_ClearFault());
    n=snprintf(reply,capacity,"%s %s\r\n",result==MOTOR_OK ? "OK" : "ERR",
        result==MOTOR_OK ? "DUAL_ACK" : Motor_ResultName(result));
    return (n>0 && (unsigned int)n<capacity) ? (uint16_t)n : 0U;
  }
  if (Equals(line,length,"STATUS1") || Equals(line,length,"STATUS2")) {
    return Motor_FormatStatus(reply,capacity,1U);
  }
  if ((length>=4U) &&
      ((memcmp(line,"KP1=",4U)==0) || (memcmp(line,"KI1=",4U)==0) ||
       (memcmp(line,"KD1=",4U)==0) || (memcmp(line,"KP2=",4U)==0) ||
       (memcmp(line,"KI2=",4U)==0) || (memcmp(line,"KD2=",4U)==0))) {
    uint32_t gainValue;
    uint8_t motorIndex=(uint8_t)(line[2]=='2');
    uint8_t gainIndex=(uint8_t)(line[1]=='P' ? 0U : (line[1]=='I' ? 1U : 2U));
    if (!ParseNumber(line+4U,(uint16_t)(length-4U),1U,&gainValue)) {
      return ReplyText(reply,capacity,"ERR INVALID_VALUE");
    }
    result=DualMotor_SetGain(motorIndex,gainIndex,(float)gainValue/1000.0f);
    if (result!=MOTOR_OK) {
      n=snprintf(reply,capacity,"ERR %s CMD=K%c%u\r\n",Motor_ResultName(result),
          line[1],(unsigned int)motorIndex+1U);
    } else {
      n=snprintf(reply,capacity,"OK K%c%u=%lu.%03lu\r\n",line[1],
          (unsigned int)motorIndex+1U,(unsigned long)(gainValue/1000U),
          (unsigned long)(gainValue%1000U));
    }
    return (n>0 && (unsigned int)n<capacity) ? (uint16_t)n : 0U;
  }
  if ((length>=5U) &&
      ((memcmp(line,"PWM1=",5U)==0) || (memcmp(line,"PWM2=",5U)==0))) {
    uint32_t pwmValue;
    uint8_t motorIndex=(uint8_t)(line[3]=='2');
    if (!ParseNumber(line+5U,(uint16_t)(length-5U),0U,&pwmValue)) {
      return ReplyText(reply,capacity,"ERR INVALID_VALUE");
    }
    result=DualMotor_SetPWM(motorIndex,pwmValue);
    if (result!=MOTOR_OK) {
      n=snprintf(reply,capacity,"ERR %s CMD=PWM%u\r\n",Motor_ResultName(result),
          (unsigned int)motorIndex+1U);
    } else {
      n=snprintf(reply,capacity,"OK PWM%u=%lu\r\n",
          (unsigned int)motorIndex+1U,(unsigned long)pwmValue);
    }
    return (n>0 && (unsigned int)n<capacity) ? (uint16_t)n : 0U;
  }
  pidReply=PIDCommand(line,length,reply,capacity,&handled);
  if (handled) { return pidReply; }
  if (Equals(line,length,"STATUS")) { return Motor_FormatStatus(reply,capacity,1U); }
  if (Equals(line,length,"HELP")) {
#if MOTOR_DEBUG_MODE
    return ReplyText(reply,capacity,"OK HELP MODE=DEBUG hello STATUS STATUS1 STATUS2 HELP STOP STOP_BOTH START START1 STOP1 START2 STOP2 START_BOTH PWM=0..100 PWM1=0..100 PWM2=0..100 EN=0|1 FR=0|1 DIR=FWD|REV BRK=0|1 CONFIRM_STOP CONFIRM_STOP2 CONFIRM_BOTH_STOP CLEAR_FAULT CLEAR_BOTH_FAULT RPM=common PID=dual RPM1=single PID1=single KP/KI/KD=0..1 KP1/KI1/KD1=0..1 KP2/KI2/KD2=0..1; EN=1/START runs at PWM=100; START2 requires wiring lock; START_BOTH and dual PID require all calibration/hardware locks");
#else
    return ReplyText(reply,capacity,"OK HELP MODE=NORMAL hello STATUS STATUS1 STATUS2 HELP STOP STOP_BOTH START START1 STOP1 START_BOTH PWM=0..100 PWM1=0..100 PWM2=0..100 EN=0|1 FR=0|1 DIR=FWD|REV BRK=0|1 CLEAR_FAULT CLEAR_BOTH_FAULT RPM=common PID=dual RPM1=single PID1=single KP/KI/KD=0..1 KP1/KI1/KD1=0..1 KP2/KI2/KD2=0..1; EN=1 arms only; START runs; START2/CONFIRM_STOP/CONFIRM_STOP2/CONFIRM_BOTH_STOP require DEBUG; START_BOTH requires all calibration/hardware/independent-stop locks");
#endif
  }
  if (Equals(line,length,"hello")) { return ReplyText(reply,capacity,"OK hello"); }
  if (Equals(line,length,"START")) {
    name="START";
    result=DualMotor_OwnsOutputs() ? MOTOR_ERR_DRIVE_ENABLED : Motor_Start();
  }
  else if (Equals(line,length,"CLEAR_FAULT")) { name="CLEAR_FAULT"; result=DualMotor_ClearFault(); }
  else if (Equals(line,length,"CONFIRM_STOP")) { name="CONFIRM_STOP"; result=Motor_ConfirmManualStop(); }
  else if (Equals(line,length,"DIR=FWD") || Equals(line,length,"DIR=REV")) {
    name="DIR"; value=(uint32_t)Equals(line,length,"DIR=REV");
    result=Motor_SetDirection(value);
  }
  else {
    if ((length >= 4U) && (memcmp(line,"PWM=",4U)==0)) { name="PWM"; offset=4U; }
    else if ((length >= 3U) && (memcmp(line,"FR=",3U)==0)) { name="FR"; offset=3U; }
    else if ((length >= 4U) && (memcmp(line,"BRK=",4U)==0)) { name="BRK"; offset=4U; }
    else if ((length >= 3U) && (memcmp(line,"EN=",3U)==0)) { name="EN"; offset=3U; }
    else { return ReplyText(reply,capacity,"ERR UNKNOWN_COMMAND"); }
    if ((length <= offset) || ((uint16_t)(length-offset) > 3U)) { return ReplyText(reply,capacity,"ERR INVALID_VALUE"); }
    for (i=offset; i<length; ++i) {
      if ((line[i] < '0') || (line[i] > '9')) { return ReplyText(reply,capacity,"ERR INVALID_VALUE"); }
      value = value*10U + (uint32_t)(line[i]-'0');
    }
    if (strcmp(name,"PWM")==0) { result=DualMotor_SetPWM(0U,value); }
    else {
      if ((length-offset != 1U) || (value > 1U)) { return ReplyText(reply,capacity,"ERR RANGE"); }
      if (strcmp(name,"FR")==0) { result=Motor_SetDirection(value); }
      else if (strcmp(name,"BRK")==0) { result=Motor_SetBrake(value); }
      else { result=Motor_SetEnable(value); }
    }
  }
  if ((result != MOTOR_OK) && (result != MOTOR_PENDING)) {
    n=snprintf(reply,capacity,"ERR %s CMD=%s\r\n",Motor_ResultName(result),name);
  } else if (result == MOTOR_PENDING) {
    n=snprintf(reply,capacity,"OK %s=PENDING STATE=STOPPING DRIVE_EN=0\r\n",name);
  } else if (strcmp(name,"PWM")==0) {
    n=snprintf(reply,capacity,"OK PWM=%lu\r\n",(unsigned long)value);
  } else if (strcmp(name,"FR")==0) {
    n=snprintf(reply,capacity,"OK FR=%s\r\n",value ? "REV" : "FWD");
  } else if (strcmp(name,"DIR")==0) {
    n=snprintf(reply,capacity,"OK DIR=%s\r\n",value ? "REV" : "FWD");
  } else if (strcmp(name,"EN")==0) {
    n=snprintf(reply,capacity,"OK EN=%s DRIVE_EN=%u STATE=%s PWM=%u EN_GPIO=%u\r\n",Motor_GetData()->enableAllowed ? "ON" : "OFF",Motor_GetData()->driveEnabled,Motor_StateName(),Motor_GetData()->pwm,MotorPort_EnableLatch());
  } else if (strcmp(name,"BRK")==0) {
    n=snprintf(reply,capacity,"OK BRK=%s STATE=%s\r\n",value ? "ON" : "OFF",Motor_StateName());
  } else if (strcmp(name,"CONFIRM_STOP")==0) {
    n=snprintf(reply,capacity,"OK CONFIRM_STOP DEBUG_STOP_ACK=%u STOP_CONFIRMED=%u SOURCE=OPERATOR\r\n",Motor_GetData()->debugStopAck,Motor_GetData()->stopConfirmed);
  } else if (MOTOR_DEBUG_MODE && ((strcmp(name,"STOP")==0) || (strcmp(name,"START")==0))) {
    n=snprintf(reply,capacity,"OK %s STATE=%s DRIVE_EN=%u PWM=%u BRK=%s\r\n",name,Motor_StateName(),Motor_GetData()->driveEnabled,Motor_GetData()->pwm,Motor_GetData()->brake ? "ON" : "OFF");
  } else {
    n=snprintf(reply,capacity,"OK %s STATE=%s\r\n",name,Motor_StateName());
  }
  return (n > 0 && (unsigned int)n < capacity) ? (uint16_t)n : 0U;
}
