#include "motor_speed.h"
#include "motor_config.h"
#include "dual_motor_config.h"
#include <string.h>
static MotorSpeedData motorSpeed[2];
static uint32_t samples[2][MOTOR_FILTER_SAMPLES];
static uint32_t sampleCount[2], sampleNext[2], lastSequence[2], lastErrors[2];
static uint32_t RPM_FromCentiHz(uint8_t motorIndex, uint32_t frequency)
{
  uint32_t ppr = motorIndex == 0U ? MOTOR_PPR : MOTOR2_PPR;
  return (uint32_t)(((uint64_t)frequency * 60U + (100U * ppr)/2U) /
                    (100U * ppr));
}
void MotorSpeed_Init(void)
{
  memset(&motorSpeed, 0, sizeof(motorSpeed));
  memset(samples, 0, sizeof(samples));
  memset(sampleCount, 0, sizeof(sampleCount));
  memset(sampleNext, 0, sizeof(sampleNext));
  memset(lastSequence, 0, sizeof(lastSequence));
  memset(lastErrors, 0, sizeof(lastErrors));
}
void MotorSpeed_Update(const SpeedCaptureState *capture, uint32_t now)
{
  MotorSpeed_UpdateChannel(0U, capture, now);
}
void MotorSpeed_UpdateChannel(uint8_t motorIndex, const SpeedCaptureState *capture, uint32_t now)
{
  uint32_t i;
  uint64_t sum = 0U;
  MotorSpeedData *speed;
  if (motorIndex > 1U) { return; }
  speed = &motorSpeed[motorIndex];
  speed->status = capture->status;
  speed->errors = capture->errors;
  speed->sequence = capture->sequence;
  speed->lastPulseMs = capture->lastPulseMs;
  speed->valid = (uint8_t)((capture->status == SPEED_NORMAL) &&
      capture->validPeriod && ((uint32_t)(now-capture->lastPulseMs) < SPEED_TIMEOUT_MS));
  if ((speed->valid == 0U) || (capture->errors != lastErrors[motorIndex]))
  {
    sampleCount[motorIndex] = sampleNext[motorIndex] = 0U;
  }
  lastErrors[motorIndex] = capture->errors;
  speed->frequencyCentiHz = speed->valid ? Speed_FrequencyCentiHz(capture, now) : 0U;
  speed->rpm = RPM_FromCentiHz(motorIndex, speed->frequencyCentiHz);
  if (speed->valid && (capture->sequence != lastSequence[motorIndex]))
  {
    samples[motorIndex][sampleNext[motorIndex]] = speed->frequencyCentiHz;
    sampleNext[motorIndex] = (sampleNext[motorIndex] + 1U) % MOTOR_FILTER_SAMPLES;
    if (sampleCount[motorIndex] < MOTOR_FILTER_SAMPLES) { sampleCount[motorIndex]++; }
  }
  lastSequence[motorIndex] = capture->sequence;
  for (i = 0U; i < sampleCount[motorIndex]; ++i) {
    sum += samples[motorIndex][i];
  }
  speed->filteredCentiHz = sampleCount[motorIndex] ?
      (uint32_t)((sum + sampleCount[motorIndex]/2U) / sampleCount[motorIndex]) : 0U;
  speed->filteredRpm = RPM_FromCentiHz(motorIndex, speed->filteredCentiHz);
}
const MotorSpeedData *MotorSpeed_Get(void) { return &motorSpeed[0]; }
const MotorSpeedData *MotorSpeed_GetChannel(uint8_t motorIndex)
{ return &motorSpeed[motorIndex < 2U ? motorIndex : 0U]; }
uint32_t Motor_GetRPM(void) { return motorSpeed[0].rpm; }
uint32_t Motor_GetFrequency(void) { return motorSpeed[0].frequencyCentiHz; }
const char *MotorSpeed_StatusName(uint8_t status)
{
  switch (status) {
  case SPEED_NORMAL: return "NORMAL";
  case SPEED_TIMEOUT: return "TIMEOUT";
  case SPEED_ANOMALY: return "ANOMALY";
  default: return "WAITING";
  }
}
