#include "motor_protocol.h"
#include "motor_control.h"
#include "motor_speed.h"
#include "motor_config.h"
#include "motor_port.h"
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
  return (n > 0 && (unsigned int)n < capacity) ? (uint16_t)n : 0U;
}
static uint8_t Equals(const uint8_t *line, uint16_t length, const char *text)
{ return (uint8_t)((strlen(text) == length) && (memcmp(line,text,length) == 0)); }
static uint16_t ReplyText(char *buffer, uint16_t capacity, const char *text)
{
  int n = snprintf(buffer, capacity, "%s\r\n", text);
  return (n > 0 && (unsigned int)n < capacity) ? (uint16_t)n : 0U;
}
uint16_t Motor_ExecuteCommand(const uint8_t *line, uint16_t length, char *reply, uint16_t capacity)
{
  uint32_t value = 0U;
  uint16_t i, offset = 0U;
  MotorResult result;
  const char *name = "";
  int n;
  if (Equals(line,length,"STATUS")) { return Motor_FormatStatus(reply,capacity,1U); }
  if (Equals(line,length,"HELP")) {
#if MOTOR_DEBUG_MODE
    return ReplyText(reply,capacity,"OK HELP MODE=DEBUG hello STATUS HELP EN=0|1 PWM=0..100 FR=0|1 DIR=FWD|REV BRK=0|1 STOP START CONFIRM_STOP CLEAR_FAULT; EN=1/START runs at PWM=100; EN=0/STOP disables+PWM=100,brake unchanged; PWM=0 maximum,100 minimum; disable+observe stop+CONFIRM_STOP before direction/brake-on; GPIO=ODR,not feedback");
#else
    return ReplyText(reply,capacity,"OK HELP MODE=NORMAL hello PWM=0..100 FR=0|1 DIR=FWD|REV BRK=0|1 EN=0|1 STATUS HELP START STOP CLEAR_FAULT; EN=1 arms only; START runs; PWM=0 maximum,100 minimum; pending stop never auto-restarts; GPIO=ODR,not feedback");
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
