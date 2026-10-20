#ifndef MOTOR_PID_CONFIG_H
#define MOTOR_PID_CONFIG_H
/* 未标定时禁止实物闭环；这些确认不能由串口命令设置。 */
#ifndef MOTOR_PID_PPR_VERIFIED
#define MOTOR_PID_PPR_VERIFIED 0
#endif
#ifndef MOTOR_PID_PWM_VERIFIED
#define MOTOR_PID_PWM_VERIFIED 1
#endif
#ifndef MOTOR_PID_RANGE_VERIFIED
#define MOTOR_PID_RANGE_VERIFIED 0
#endif
/* 用户确认PWM增大转速降低；稳定区间仍未测。
 * +1: PA6占空比增大则转速增大；-1: 相反；0: 未测。 */
#ifndef MOTOR_PID_PWM_DIRECTION
#define MOTOR_PID_PWM_DIRECTION -1
#endif
#ifndef MOTOR_PID_PWM_MIN
#define MOTOR_PID_PWM_MIN 0U
#endif
#ifndef MOTOR_PID_PWM_MAX
#define MOTOR_PID_PWM_MAX 0U
#endif
#ifndef MOTOR_PID_RPM_MIN
#define MOTOR_PID_RPM_MIN 0U
#endif
#ifndef MOTOR_PID_RPM_MAX
#define MOTOR_PID_RPM_MAX 0U
#endif
/* 以下是调度/软件保护上限，不是实测运行范围或推荐整定值。 */
#define MOTOR_PID_PERIOD_MS 100U
#define MOTOR_PID_MAX_GAP_MS 300U
#define MOTOR_PID_FRESH_MS 300U
#define MOTOR_PID_RAMP_RPM_S 100.0f
#define MOTOR_PID_PWM_SLEW_S 2.0f
#define MOTOR_PID_INTEGRAL_LIMIT 100.0f
#define MOTOR_PID_D_FILTER_S 0.2f
#endif
