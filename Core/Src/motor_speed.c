#include "motor_speed.h"
#include "motor_config.h"
#include <string.h>
static MotorSpeedData motorSpeed;
static uint32_t samples[MOTOR_FILTER_SAMPLES];
static uint32_t sampleCount, sampleNext, lastSequence, lastErrors;
static uint32_t RPM_FromCentiHz(uint32_t frequency)
{
  return (uint32_t)(((uint64_t)frequency * 60U + (100U * MOTOR_PPR)/2U) /
                    (100U * MOTOR_PPR));
}
void MotorSpeed_Init(void)
{
  memset(&motorSpeed, 0, sizeof(motorSpeed));
  memset(samples, 0, sizeof(samples));
  sampleCount = sampleNext = lastSequence = lastErrors = 0U;
}
void MotorSpeed_Update(const SpeedCaptureState *capture, uint32_t now)
{
  uint32_t i;
  uint64_t sum = 0U;
  motorSpeed.status = capture->status;
  motorSpeed.errors = capture->errors;
  motorSpeed.sequence = capture->sequence;
  motorSpeed.lastPulseMs = capture->lastPulseMs;
  motorSpeed.valid = (uint8_t)((capture->status == SPEED_NORMAL) &&
      capture->validPeriod && ((uint32_t)(now-capture->lastPulseMs) < SPEED_TIMEOUT_MS));
  if ((motorSpeed.valid == 0U) || (capture->errors != lastErrors))
  {
    sampleCount = sampleNext = 0U;
  }
  lastErrors = capture->errors;
  motorSpeed.frequencyCentiHz = motorSpeed.valid ? Speed_FrequencyCentiHz(capture, now) : 0U;
  motorSpeed.rpm = RPM_FromCentiHz(motorSpeed.frequencyCentiHz);
  if (motorSpeed.valid && (capture->sequence != lastSequence))
  {
    samples[sampleNext] = motorSpeed.frequencyCentiHz;
    sampleNext = (sampleNext + 1U) % MOTOR_FILTER_SAMPLES;
    if (sampleCount < MOTOR_FILTER_SAMPLES) { sampleCount++; }
  }
  lastSequence = capture->sequence;
  for (i = 0U; i < sampleCount; ++i) { sum += samples[i]; }
  motorSpeed.filteredCentiHz = sampleCount ? (uint32_t)((sum+sampleCount/2U)/sampleCount) : 0U;
  motorSpeed.filteredRpm = RPM_FromCentiHz(motorSpeed.filteredCentiHz);
}
const MotorSpeedData *MotorSpeed_Get(void) { return &motorSpeed; }
uint32_t Motor_GetRPM(void) { return motorSpeed.rpm; }
uint32_t Motor_GetFrequency(void) { return motorSpeed.frequencyCentiHz; }
const char *MotorSpeed_StatusName(uint8_t status)
{
  switch (status) {
  case SPEED_NORMAL: return "NORMAL";
  case SPEED_TIMEOUT: return "TIMEOUT";
  case SPEED_ANOMALY: return "ANOMALY";
  default: return "WAITING";
  }
}
