#ifndef MOTOR_PORT_H
#define MOTOR_PORT_H
#include <stdint.h>
/* Internal hardware adapter: application code must use Motor_Set*(). */
void MotorPort_GPIOInit(void);
uint8_t MotorPort_Healthy(void);
uint8_t MotorPort_HardwareVerified(void);
/* Direct active-low EN. Locked NORMAL builds force HIGH even if requested.
 * This is an output request, never an EN-terminal voltage measurement. */
void MotorPort_Enable(uint8_t enabled);
void MotorPort_Brake(uint8_t brake);
void MotorPort_Direction(uint8_t reverse);
/* ODR 锁存值，不是驱动器端口反馈。 */
uint8_t MotorPort_EnableLatch(void);
uint8_t MotorPort_BrakeLatch(void);
uint8_t MotorPort_BrakeIsOutput(void);
void MotorPort_PWM(uint8_t duty);
void MotorPort_PWMCommit(void);
uint32_t MotorPort_Millis(void);
uint8_t MotorPort_IndependentStop(void);
void Motor_EmergencyOff(void);
#endif
