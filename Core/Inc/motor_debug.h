#ifndef MOTOR_DEBUG_H
#define MOTOR_DEBUG_H
#include "motor_control.h"
/* 调试路径独立于 NORMAL，所有入口仍通过 Motor_* API 调用。 */
void MotorDebug_Init(MotorData *m);
void MotorDebug_Service(MotorData *m, uint8_t usbConnected);
MotorResult MotorDebug_Enable(MotorData *m, uint32_t enable);
MotorResult MotorDebug_Stop(MotorData *m);
MotorResult MotorDebug_Direction(MotorData *m, uint32_t reverse);
MotorResult MotorDebug_Brake(MotorData *m, uint32_t brake);
MotorResult MotorDebug_ConfirmStop(MotorData *m);
MotorResult MotorDebug_ClearFault(MotorData *m);
#endif
