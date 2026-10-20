#include "motor_protocol.h"
#include "motor_control.h"
#include "motor_speed.h"
#include "motor_config.h"
#include "motor_port.h"
#include "motor_pid.h"
#include "motor_pid_config.h"
#include <string.h>
#include <stdio.h>
uint16_t Motor_FormatStatus(char *buffer, uint16_t capacity, uint8_t query)
{
  const MotorData *m = Motor_GetData();
  const MotorSpeedData *s = MotorSpeed_Get();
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
    unsigned long kp=(unsigned long)(p->kp*1000.0f+0.5f);
    unsigned long ki=(unsigned long)(p->ki*1000.0f+0.5f);
    unsigned long kd=(unsigned long)(p->kd*1000.0f+0.5f);
    int extra=snprintf(buffer+n-2,capacity-(unsigned int)n+2U,
      ",CTRL=%s,TARGET_RPM=%lu,RAMP_RPM=%lu,ERROR_RPM=%ld,KP=%lu.%03lu,KI=%lu.%03lu,KD=%lu.%03lu,PID_STATE=%s,PID_CAL=%u,PPR=%u,PPR_VERIFIED=%u\r\n",
      p->automatic ? "PID" : "MANUAL",(unsigned long)p->targetRpm,
      (unsigned long)p->rampRpm,(long)p->errorRpm,kp/1000U,kp%1000U,ki/1000U,ki%1000U,
      kd/1000U,kd%1000U,MotorPid_StateName(),MotorPid_Calibrated(),(unsigned int)MOTOR_PPR,MOTOR_PID_PPR_VERIFIED);
    if (extra>0 && (unsigned int)extra<capacity-(unsigned int)n+2U) { return (uint16_t)(n-2+extra); }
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
  else if (length>=3U && memcmp(line,"KP=",3U)==0) { name="KP"; offset=3U; gain=1U; }
  else if (length>=3U && memcmp(line,"KI=",3U)==0) { name="KI"; offset=3U; gain=1U; }
  else if (length>=3U && memcmp(line,"KD=",3U)==0) { name="KD"; offset=3U; gain=1U; }
  else { *handled=0U; return 0U; }
  if (!ParseNumber(line+offset,(uint16_t)(length-offset),gain,&value)) { return ReplyText(reply,capacity,"ERR INVALID_VALUE"); }
  if (strcmp(name,"PID")==0) {
    if (length-offset!=1U) { return ReplyText(reply,capacity,"ERR RANGE"); }
    result=MotorPid_SetMode(value);
  } else if (strcmp(name,"RPM")==0) { result=MotorPid_SetTarget(value); }
  else { result=MotorPid_SetGain((uint8_t)(name[1]=='P' ? 0U : (name[1]=='I' ? 1U : 2U)),(float)value/1000.0f); }
  if (result!=MOTOR_OK && result!=MOTOR_PENDING) { n=snprintf(reply,capacity,"ERR %s CMD=%s\r\n",Motor_ResultName(result),name); }
  else if (gain) { n=snprintf(reply,capacity,"OK %s=%lu.%03lu\r\n",name,(unsigned long)(value/1000U),(unsigned long)(value%1000U)); }
  else { n=snprintf(reply,capacity,"OK %s=%lu CTRL=%s\r\n",name,(unsigned long)value,MotorPid_Automatic() ? "PID" : "MANUAL"); }
  return (n>0 && (unsigned int)n<capacity) ? (uint16_t)n : 0U;
}
uint16_t Motor_ExecuteCommand(const uint8_t *line, uint16_t length, char *reply, uint16_t capacity)
{
  uint32_t value = 0U;
  uint16_t i, offset = 0U;
  MotorResult result;
  const char *name = "";
  int n;
  uint8_t handled;
  uint16_t pidReply=PIDCommand(line,length,reply,capacity,&handled);
  if (handled) { return pidReply; }
  if (Equals(line,length,"STATUS")) { return Motor_FormatStatus(reply,capacity,1U); }
  if (Equals(line,length,"HELP")) {
#if MOTOR_DEBUG_MODE
    return ReplyText(reply,capacity,"OK HELP MODE=DEBUG hello STATUS HELP EN=0|1 PWM=0..100 FR=0|1 DIR=FWD|REV BRK=0|1 STOP START CONFIRM_STOP CLEAR_FAULT; EN=1/START runs at PWM=100; EN=0/STOP disables+PWM=100,brake unchanged; PWM=0 maximum,100 minimum; disable+observe stop+CONFIRM_STOP before direction/brake-on; GPIO=ODR,not feedback; PID=0|1 RPM=integer KP=0..1 KI=0..1 KD=0..1 (max 3 decimals); PID=1 requires calibrated running feedback; PID=0 manual holds PWM; PWM rejected in PID");
#else
    return ReplyText(reply,capacity,"OK HELP MODE=NORMAL hello PWM=0..100 FR=0|1 DIR=FWD|REV BRK=0|1 EN=0|1 STATUS HELP START STOP CLEAR_FAULT; EN=1 arms only; START runs; PWM=0 maximum,100 minimum; pending stop never auto-restarts; GPIO=ODR,not feedback; PID=0|1 RPM=integer KP=0..1 KI=0..1 KD=0..1 (max 3 decimals); PID=1 requires calibrated running feedback; PID=0 manual holds PWM; PWM rejected in PID");
#endif
  }
  if (Equals(line,length,"hello")) { return ReplyText(reply,capacity,"OK hello"); }
  if (Equals(line,length,"START")) { name="START"; result=Motor_Start(); }
  else if (Equals(line,length,"STOP")) { name="STOP"; result=Motor_Stop(); }
  else if (Equals(line,length,"CLEAR_FAULT")) { name="CLEAR_FAULT"; result=Motor_ClearFault(); }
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
    if (strcmp(name,"PWM")==0) { result=Motor_SetPWM(value); }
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
