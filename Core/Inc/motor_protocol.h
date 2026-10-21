#ifndef MOTOR_PROTOCOL_H
#define MOTOR_PROTOCOL_H
#include <stdint.h>
#define MOTOR_STATUS_CAPACITY 1280U
uint16_t Motor_FormatStatus(char *buffer, uint16_t capacity, uint8_t query);
uint16_t Motor_ExecuteCommand(const uint8_t *line, uint16_t length, char *reply, uint16_t capacity);
#endif
