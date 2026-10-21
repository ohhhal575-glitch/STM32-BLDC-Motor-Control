#ifndef MOTOR_SPEED_H
#define MOTOR_SPEED_H
#include <stdint.h>
#include "speed_capture.h"
typedef struct {
  uint32_t frequencyCentiHz, rpm, filteredRpm, filteredCentiHz;
  uint32_t lastPulseMs, errors, sequence;
  uint8_t valid, status;
} MotorSpeedData;
void MotorSpeed_Init(void);
void MotorSpeed_Update(const SpeedCaptureState *capture, uint32_t now);
void MotorSpeed_UpdateChannel(uint8_t motorIndex, const SpeedCaptureState *capture, uint32_t now);
const MotorSpeedData *MotorSpeed_Get(void);
const MotorSpeedData *MotorSpeed_GetChannel(uint8_t motorIndex);
uint32_t Motor_GetRPM(void); /* raw mechanical RPM; check valid first */
uint32_t Motor_GetFrequency(void); /* raw hundredths of Hz; check valid first */
const char *MotorSpeed_StatusName(uint8_t status);
#endif
