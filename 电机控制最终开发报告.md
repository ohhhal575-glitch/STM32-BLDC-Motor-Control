# EN直接连接修正最终报告

已在指定原工程完成最小修正：PB10直接连接EN时，高电平请求禁止、低电平请求允许。
默认固件继续锁定运行。原工程主机测试通过，Keil Rebuild All为0错误、0警告。

## 实际工程与备份

- 工作目录：`C:\Users\17156\Documents\Codex\2026-10-19\stm32-stm32-stm32f103cbt6-stm32cubemx-stm32-hal`。
- 修改工程：`C:\Users\17156\Desktop\电机调试\sv调试\STM32_USB_PWM_Test`。
- Keil工程：`C:\Users\17156\Desktop\电机调试\sv调试\STM32_USB_PWM_Test\MDK-ARM\STM32_USB_PWM_Test.uvprojx`。
- 修改前独立完整备份：`C:\Users\17156\Desktop\电机调试\sv调试\STM32_USB_PWM_Test\Backup_MotorControl_20261019_234301`，545个文件逐一核对SHA256；包含已有备份和用户文件。
- 原工程不是Git仓库；没有执行重置、清理或提交操作。写回前再次检查文件哈希，防止覆盖备份后出现的用户修改。
- STM32F103CB、HAL实现；本地HAL源码版本宏1.1.10，ARMCC V5.06 update 5 build 528、Keil.STM32F1xx_DFP.2.4.1。
- 实际配置：SYSCLK 72MHz、TIM2计数1MHz、TIM3 PA6 PWM 1kHz，均保持。

## 修正前发现与处理

原`motor_port.c`仍使用EN三极管反相假设。GPIO初始化、MotorPort_Enable(0)、Motor_EmergencyOff都输出PB10低，IOC也将初值设为RESET。这与用户确认的直接连接、低有效EN相反。旧`MOTOR_EN_ACTIVE_GPIO=1`宏没有被实际输出接口引用，单改宏不足以修复。

现在由MotorPort_Enable统一写PB10，使用有效电平宏0；初始化先调用禁止接口预装高，再打开推挽输出模式。紧急停止调用同一接口；IOC初值同步为SET。锁定版本收到适配层使能请求也保持高。

| 条件 | 软件许可EN | DRIVE_EN请求 | PB10目标 |
|---|---|---|---|
| 初始化/禁用/故障 | OFF | 0 | 高 |
| EN=1被硬件锁拒绝 | OFF | 0 | 高 |
| 模拟已满足联锁、EN=1进入READY | ON | 0 | 高 |
| 模拟START全部检查通过 | ON | 1 | 低 |
| 运行中EN=0或STOP | OFF | 0 | 高 |

需求测试项“EN=1立即低”与“EN=1仅许可且不得绕过START”存在语义冲突。保留既有许可/启动分离：EN=1只授予软件许可，真正允许输出由START控制；适配接口的enable=true才是低有效请求，并继续受硬件锁限制。没有修改命令名称或报文格式。

## 修改文件

| 文件 | 修改原因 |
|---|---|
| Core/Inc/motor_config.h | EN有效电平改为0，注明直接连接 |
| Core/Src/motor_port.c | 高电平预装；统一初始化、输出和紧急禁止的EN映射 |
| Core/Inc/motor_port.h | 说明硬件锁及输出请求语义 |
| STM32_USB_PWM_Test.ioc | 唯一配置差异为PB10.PinState：RESET→SET |
| work/motor_tests/test_motor.c | 更新EN断言，增加初始化顺序、全部故障、命令许可及测速同一行一致性测试 |
| work/motor_tests/stm32f1xx_hal.h | 测试专用中断恢复注入钩子，不参与固件编译 |
| 电机控制工程完整说明.txt | 更正EN接线、状态证据边界、用户已测结果和本次验证记录 |

同时生成本报告、补丁、构建/验证证据及测试日志；`电机控制最终开发报告.md`更新为本轮结果。原有报告和日志已留存在独立备份中。

107个未涉及修改的源码、头文件、启动文件和Keil工程文件逐文件SHA256与本轮备份一致。包括main.c、gpio.c、tim.c、speed_capture.h、motor_control.c、motor_speed.c、motor_protocol.c、USB CDC实现、SWD配置及Keil源文件分组。motor_port.c中的PWM计算、F/R和BRK函数保持原样。没有重新生成CubeMX工程；旧CubeMX加载记录是上一轮证据，本轮IOC采用单键差异核对。

## 状态与测量的边界

EN是软件许可；DRIVE_EN是使能输出请求；STATE是软件控制流程。READY不能使能输出，RUNNING也不等于独立证实机械转动。DIR/BRK是软件设定，默认BRK=UNKNOWN。

GPIO模式和ODR读回仅证明寄存器配置，不能证明PB10电压、EN端电压或驱动器真实使能；当前没有这些独立反馈，均标为未测量。DISABLED同时收到有效RPM可由滑行、外部反拖、外部使能条件或电气问题造成，保留反馈并要求实测判因，不能据此单独下结论。

用户已确认原PA6/S8050调速工作、PA0连续SPEED脉冲及SSCOM有效频率/RPM。本次没有重新进行实物验证。

## 测速一致性核验

ISR只更新捕获状态。Speed_Service保存PRIMASK，关中断后取时基、处理超时并复制完整捕获结构，再恢复原中断状态；包含64位周期和时间戳。频率、RPM和平均数据仅由主循环统一更新，STATUS及周期上报在同一主循环格式化，没有并发写入该发布结构。

因此没有发现需要修改测速算法的数据竞争问题。保留原算法，通过新测试验证：快照恢复中断后立刻出现下一次捕获，当前报文仍使用旧快照，下一次主循环才成套发布新数据；同一测量序号不会重复进入平均窗口。

MOTOR_POLE_PAIRS=2，PPR=3×2=6；RPM=60f/(3P)=10f。原始RPM由同一原始百分之一Hz计算，平均RPM由同一五样本平均频率计算，使用64位中间量及整数四舍五入。例：600.24Hz→6002RPM；400.05Hz→4001RPM。

| 软件输入 | 预期/实际软件结果 |
|---|---|
| 无脉冲 | WAITING、SPEED_VALID=0，数值0为无测量占位 |
| 100Hz | 1000RPM，通过 |
| 500Hz | 5000RPM，通过 |
| 1000Hz | 10000RPM，通过 |
| 超时或捕获异常 | 原始/平均频率及RPM归零，分别TIMEOUT/ANOMALY、VALID=0 |
| 4极对配置、100Hz | PPR=12、500RPM，通过 |

这些是公式和采集代码的模拟测试点，不是实物调速命令或允许最高转速。

## 软件回归与编译

在原工程运行`work/Run-MotorTests.ps1`，四种主机配置全部通过：默认硬件锁、模拟BRK低有效、模拟BRK高有效、模拟USB失联保持策略；另通过4极对换算用例。模拟解锁宏及停转检测桩仅存在于主机测试，没有写入交付固件。

覆盖五档PWM命令及CCR=0/250/500/750/1000、捕获溢出/竞态、过捕获、毫秒计数回卷、原始/平均一致性、失效清零、500ms上报及STATUS、CR/LF/CRLF、非法命令、USB忙缓冲保护/溢出/重连，以及运行中换向、刹车、停转超时、故障恢复。新增EN高预装检查、许可与START分离、锁定接口拒绝、全部故障及紧急路径高电平请求、DISABLED仍保留有效RPM等回归。

真实Keil编译时间：2026-10-19T23:48:34.7499409+08:00 至 2026-10-19T23:48:42.9014694+08:00。
采用UV4 `-r` Rebuild All，等待进程完成，退出码0；读取真实日志得到 **0 Error(s), 0 Warning(s)**。
Code=21680、RO-data=1096、RW-data=508、ZI-data=9908字节；静态RAM=10416字节。
原2KB栈保持，调用链报告1128字节加未知路径，仍需实物栈水位验收，未视作绝对栈上界。
AXF/HEX时间均晚于本次构建开始，SHA256已记录。HEX：`A5990CCD4C5C2EBCBC65FB193E9D5C9E2BD08D19D496F2B3EF4F770BDA22DAF0`。

## 保留的联锁与未完成硬件项

- MOTOR_HW_VERIFIED=0：EN输入电压/电流、内部偏置、3.3V兼容性和复位默认状态仍不明确，保持拒绝启动。
- MOTOR_BRK_ACTIVE_GPIO=-1：随附说明书BRK极性矛盾；PB1继续输入，不试探制动。PB0/PB1实际接线仍待确认。
- MotorPort_IndependentStop默认返回0：SPEED无脉冲不证明静止，不能替换成永真；没有独立停转证据就不自动换向或重启。
- USB持续失联1000ms后撤销许可并锁定故障的默认策略保持；短暂抖动和重连不会自动启动。
- 复位/掉电/初始化前PB10可能高阻。预装高只解决配置为输出时的初值，不能单靠软件保证复位期间EN禁止。早期紧急路径若尚未配置输出，也仅设置锁存器。

下一步应先取得驱动器EN接口规格，在功率隔离并另行授权的条件下记录PB10和EN各自实际电压、掉电/复位瞬态与门限裕量；再决定外部默认禁止偏置或独立硬件许可方案。不得直接照搬三极管端子的5V上拉到PB10。后续测速定量校准和PPR核验、BRK/F/R接线与动作验收、独立停转检测和故障注入步骤已写入中文完整说明。

本轮未烧录、未连接调试目标、未向电机发送START、未改接线或供电、未解除硬件锁。软件测试和编译通过不等于EN端子或实物安全验证通过。

## 本轮证据文件

工程根目录包含：`Build_ENCorrection_Rebuild.log`、`Test_ENCorrection.log`、`EN修正_构建证据.json`、`EN修正_验证证据.json`、`EN修正.patch`、`EN修正最终报告.md`和更新的完整说明。
原`Build_MotorControl_Rebuild.log`和`MotorControl_构建证据.json`等为上一轮历史记录；本轮以EN修正命名证据为准。
