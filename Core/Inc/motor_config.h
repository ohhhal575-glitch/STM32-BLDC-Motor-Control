#ifndef MOTOR_CONFIG_H
#define MOTOR_CONFIG_H
/* DEBUG 仅供人工硬件调试；改为 0 后恢复正式联锁，不代表硬件已验证。 */
#ifndef MOTOR_DEBUG_MODE
#define MOTOR_DEBUG_MODE 1
#endif
#if (MOTOR_DEBUG_MODE != 0) && (MOTOR_DEBUG_MODE != 1)
#error MOTOR_DEBUG_MODE_must_be_0_or_1
#endif
/* NORMAL remains locked until hardware and independent stop are verified. */
#ifndef MOTOR_HW_VERIFIED
#define MOTOR_HW_VERIFIED 0
#endif
/* 用户确认：BRK 直接连接，低电平刹车；接线和停转验证仍由硬件锁保护。 */
#ifndef MOTOR_BRK_ACTIVE_GPIO
#define MOTOR_BRK_ACTIVE_GPIO 0
#endif
/* PB10 connects directly to EN: LOW enables, HIGH disables. No S8050. */
#define MOTOR_EN_ACTIVE_GPIO 0
#define MOTOR_FR_REVERSE_GPIO 1
/* 沿用已验证的反向调速关系：PA6 恒高为最小 SV 请求，非物理停转证明。 */
#define MOTOR_DEBUG_IDLE_PWM 100U
#ifndef MOTOR_POLE_PAIRS
#define MOTOR_POLE_PAIRS 2U
#endif
#ifndef MOTOR_PPR
#define MOTOR_PPR (3U * MOTOR_POLE_PAIRS)
#endif
#if (MOTOR_PPR < 1U) || (MOTOR_PPR > 10000U)
#error Invalid_motor_PPR
#endif
#ifndef MOTOR_FILTER_SAMPLES
#define MOTOR_FILTER_SAMPLES 5U
#endif
#ifndef MOTOR_USB_STOP_ON_LOSS
#define MOTOR_USB_STOP_ON_LOSS 1
#endif
#define MOTOR_USB_LOSS_MS 1000U
#define MOTOR_USB_STABLE_MS 500U
#define MOTOR_START_FEEDBACK_MS 3000U
#define MOTOR_STOP_TIMEOUT_MS 20000U
#define MOTOR_STOP_HOLD_MS 500U
#define MOTOR_STOP_MAX_RPM 50U
#define MOTOR_STOP_FRESH_MS 100U
#define MOTOR_BRAKE_SETTLE_MS 500U
/* Even a low SPEED measurement is insufficient without independent stop proof.
 * Implement MotorPort_IndependentStop() using an accepted external sensor.
 * The supplied weak implementation always returns false. */
#if (MOTOR_HW_VERIFIED || MOTOR_DEBUG_MODE) && ((MOTOR_BRK_ACTIVE_GPIO < 0) || (MOTOR_BRK_ACTIVE_GPIO > 1))
#error Confirm_BRK_polarity_before_unlocking_hardware
#endif
#if (MOTOR_POLE_PAIRS < 1) || (MOTOR_POLE_PAIRS > 100) || (MOTOR_FILTER_SAMPLES < 1) || (MOTOR_FILTER_SAMPLES > 32)
#error Invalid_motor_speed_configuration
#endif
#endif
