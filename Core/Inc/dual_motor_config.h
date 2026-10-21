#ifndef DUAL_MOTOR_CONFIG_H
#define DUAL_MOTOR_CONFIG_H

#include "motor_config.h"
#include "motor_pid_config.h"

/* 第二路硬件及两台机械方向均未完成实物确认，禁止由串口修改这些锁。 */
#ifndef DUAL_MOTOR2_HW_VERIFIED
#define DUAL_MOTOR2_HW_VERIFIED 0
#endif
#ifndef DUAL_M1_DIRECTION_VERIFIED
#define DUAL_M1_DIRECTION_VERIFIED 0
#endif
#ifndef DUAL_M2_DIRECTION_VERIFIED
#define DUAL_M2_DIRECTION_VERIFIED 0
#endif
#ifndef MOTOR2_DEBUG_WIRING_VERIFIED
#define MOTOR2_DEBUG_WIRING_VERIFIED 0
#endif

/* 两台驱动器固定为相反的 F/R 请求；机械安装方向仍需人工确认。 */
#define DUAL_M1_REVERSE 0U
#define DUAL_M2_REVERSE 1U

#ifndef MOTOR2_PPR
#define MOTOR2_PPR 6U
#endif
#ifndef MOTOR2_PPR_VERIFIED
#define MOTOR2_PPR_VERIFIED 0
#endif
#ifndef MOTOR2_PWM_VERIFIED
#define MOTOR2_PWM_VERIFIED 0
#endif
#ifndef MOTOR2_RANGE_VERIFIED
#define MOTOR2_RANGE_VERIFIED 0
#endif
#ifndef MOTOR2_PWM_DIRECTION
#define MOTOR2_PWM_DIRECTION -1
#endif
#ifndef MOTOR2_PWM_MIN
#define MOTOR2_PWM_MIN 0U
#endif
#ifndef MOTOR2_PWM_MAX
#define MOTOR2_PWM_MAX 0U
#endif
#ifndef MOTOR2_RPM_MIN
#define MOTOR2_RPM_MIN 0U
#endif
#ifndef MOTOR2_RPM_MAX
#define MOTOR2_RPM_MAX 0U
#endif

/* 转速差监测阈值必须经过实物验证后才允许启用。 */
#ifndef DUAL_RPM_DIFF_MONITOR
#define DUAL_RPM_DIFF_MONITOR 0
#endif
#define DUAL_RPM_DIFF_LIMIT       300U
#define DUAL_RPM_DIFF_HOLD_MS     1000U
#define DUAL_RPM_DIFF_GRACE_MS    5000U
#define DUAL_START_FEEDBACK_MS    3000U
#define DUAL_USB_LOSS_MS          MOTOR_USB_LOSS_MS

#if (MOTOR2_PPR < 1U) || (MOTOR2_PPR > 10000U)
#error Invalid_motor2_PPR
#endif
#if (MOTOR2_PWM_DIRECTION < -1) || (MOTOR2_PWM_DIRECTION > 1)
#error Invalid_motor2_PWM_direction
#endif

#endif
