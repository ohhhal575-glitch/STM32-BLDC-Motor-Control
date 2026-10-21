# 双电机 SSCOM 命令表

命令区分大小写，使用 ASCII。每条以 CR、LF 或 CRLF 结束；仅历史 hello 允许无换行。命令体最长 32 字节。增益为 0..1 的非负十进制，最多三位小数，不支持符号、指数、NaN、Inf、空白和尾随字符。所有参数上电重新初始化，不写 Flash。

## 1. 查询与停止

| 命令 | 当前行为 |
|---|---|
| hello | 返回 OK hello |
| HELP | 简要帮助 |
| STATUS | 双机与兼容字段完整快照 |
| STATUS1、STATUS2 | STATUS 的别名，均返回两台完整快照 |
| STOP、STOP_BOTH | 两路 EN 撤销、两套 PI 取消；不盲目施加机械刹车 |
| STOP1、STOP2 | 双机运行时同样停止两台；STOP1 保守撤销两路，STOP2 在 M1 独立运行时只停止 M2 |
| EN=0 | 双机运行期间转入统一停止；原 M1 停止联锁仍有效 |

NORMAL 返回 PENDING 时表示等待独立停转确认，不能解释为 EN 仍保持使能。STOP 不清除故障；软件撤销 EN 不能证明转子已经停止。

## 2. 双机控制与整定

| 命令 | 范围、条件与效果 |
|---|---|
| RPM=n | 同时设置两台公共目标；需双机标定许可，范围为两台实测 RPM 区间交集；不启动 |
| RPM=0 | 清零公共目标；双机正在运行时统一撤销 EN |
| START_BOTH | 标定、机械方向、硬件锁、USB 稳定、两台停止、刹车释放、PWM/目标范围及通道检查全通过后，进入双机手动运行 |
| PID=1 | 只接管已经运行且两台反馈有效的双机；不使能，检查每台 Kp/Ki 至少一项非零 |
| PID=0 | 退出双 PI，保持当前 PWM；两台若原在运行则仍运行，停止请发 STOP |
| PWM1=n、PWM2=n | 0..100；禁用时波形测试，单机手动时调对应台；双机手动仅允许各自标定区间；任一双 PI 自动运行则拒绝 |
| KP1=x、KI1=x、KD1=x | M1 双机控制实例增益；自动时拒绝修改 |
| KP2=x、KI2=x、KD2=x | M2 独立增益；自动时拒绝修改 |
| CONFIRM_STOP2 | DEBUG 操作者已观察第二台停止的一次声明；两台必须禁用、USB 稳定 |
| CONFIRM_BOTH_STOP | DEBUG 操作者已观察两台停止；分别置人工声明，不解除硬件或标定锁 |
| CLEAR_BOTH_FAULT | 在停止和确认条件满足后清双机故障；原 M1 清故障条件也要满足；不重启 |

当前固件 PID_CAL=0；RPM 非零、START_BOTH、PID=1 应返回 CALIBRATION_REQUIRED。禁止为了让命令成功而复制模拟测试的确认宏。该拒绝是预期保护。

## 3. 保留的 M1 功能与 M2 单台调试

| 命令 | 行为 |
|---|---|
| PWM=n | M1 的 PWM1 别名 |
| EN=1、START、START1 | 原 M1 使能/启动；DEBUG 明确请求时先恢复 PWM=100；NORMAL EN=1 仅 READY，START 另检查硬件、USB、停转；双机/M2 拥有输出期间拒绝 |
| FR=0/1、DIR=FWD/REV | 原 M1 方向命令，保持原停止确认要求；双机或 M2 运行期间拒绝 |
| BRK=0/1 | 原 M1 刹车释放/施加，保持原停止条件；双机或 M2 运行期间拒绝 |
| CONFIRM_STOP | 原 M1 DEBUG 人工停止声明，非正式独立停转反馈 |
| CLEAR_FAULT | 统一清故障入口；双机故障使用双机确认条件 |
| RPM1=n、PID1=0/1 | 保留单电机算法的明确入口，仅 M1 独占运行时可投入；原 M1 标定锁继续有效 |
| KP=x、KI=x、KD=x | 保留单电机参数入口，同时更新 M1 的双机实例相应增益；任一相关自动模式运行时拒绝 |
| START2 | DEBUG 第二台手动调试；默认接线锁为 0，返回 HW_UNVERIFIED；验收接线后仍需 CONFIRM_STOP2、USB 稳定、M1 禁用、无故障，启动只请求 PWM2=100 |
| STOP2 | 停止第二台；双机阶段会统一停止 |

第二台没有普通 F/R 修改命令，固定请求 REV。第一台单独调试允许原方向协议，投入双机前必须重新确认两台已停和固定机械转向。

## 4. 状态解释

SYSTEM_STATE 表示协调器状态；STATE/M1_STATE 为原 M1 状态机，M2_STATE 为第二台软件状态。CTRL 表示当前自动/手动；TARGET_RPM 唯一表示公共目标，SINGLE_TARGET_RPM 表示保留的单电机目标。PWM、M1_PWM、M2_PWM 为实际软件命令值；示波器才可确认引脚波形。

两台分别输出 RPM、RPM_AVG、SPEED_VALID、CAP_ERRORS、PID_STATE；另有 M2_SPEED_STATUS、EN 锁存、方向锁存、硬件/人工停止确认位和 DIFF_VALID。M1 的旧 FREQ/RPM 等字段继续保留。无效 RPM=0 不能解释为已停。

FAULT_SOURCE：0=系统/通信或无法归属单台，1=M1，2=M2。FAULT_CODE 为首个协调故障原因；FAULT 为原 M1 故障枚举，可能因统一停机而记录关联故障。ALM 未接入，不代表实际驱动器健康已确认。重连、清故障、设置目标或设置增益均不能自动启动。

常见拒绝：CALIBRATION_REQUIRED、HW_UNVERIFIED、STOP_UNCONFIRMED、MANUAL_STOP_REQUIRED、USB_UNSTABLE、PID_ACTIVE、DRIVE_ENABLED、FEEDBACK_INVALID、GAINS_REQUIRED、RANGE。
