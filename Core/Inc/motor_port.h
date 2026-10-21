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
/* 第二路端口：PB11 EN2、PB12 F/R2、PB13 BRK2、PA7 TIM3_CH2。 */
void MotorPort2_GPIOInit(void);
uint8_t MotorPort2_Healthy(void);
void MotorPort2_Enable(uint8_t enabled);
void MotorPort2_Brake(uint8_t brake);
void MotorPort2_Direction(uint8_t reverse);
uint8_t MotorPort2_EnableLatch(void);
uint8_t MotorPort2_BrakeLatch(void);
uint8_t MotorPort2_DirectionLatch(void);
uint8_t MotorPort_DirectionLatch(void);
uint8_t MotorPort_PWMHealthy(void);
uint8_t MotorPort2_PWMHealthy(void);
uint8_t MotorPort2_IndependentStop(void);
void MotorPort2_PWM(uint8_t duty);
void MotorPort2_PWMCommit(void);
uint32_t MotorPort_Millis(void);
uint8_t MotorPort_IndependentStop(void);
void Motor_EmergencyOff(void);
#endif
