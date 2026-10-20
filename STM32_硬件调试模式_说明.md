# STM32硬件调试模式说明

日期：2026-10-20（Asia/Shanghai）。实际工程：`C:\Users\17156\Desktop\电机调试\sv调试\STM32_USB_PWM_Test`。

本次交付默认`MOTOR_DEBUG_MODE=1`，`MOTOR_HW_VERIFIED`仍为0。已完成源码修改、DEBUG/NORMAL主机模拟测试及两种模式的Keil全量构建。**未烧录、未打开实物串口、未启动电机、未改变接线。GPIO空载验证和电机验证尚待用户人工进行。**

## 1. 原问题与复核结论

本轮重新读取了实际磁盘的`main.c`、`tim.c`、`gpio.c`、USB CDC实现、控制/端口/协议/测速文件及相关头文件、IOC、Keil项目；没有依据历史报告盲改。

修改前实际情况仍为：

- `motor_config.h`中`MOTOR_HW_VERIFIED=0`。
- `Motor_SetEnable(1)`和`Motor_Start()`首先受硬件验证条件限制。
- `MotorPort_Enable()`在未验证时，即使传入1也向PB10写高电平。
- PB1在未验证版本中被配置为输入，刹车函数不驱动该引脚。
- `MotorPort_IndependentStop()`弱实现固定返回0，无法满足正式模式的停转联锁。
- `Motor_SetPWM()`调用`MotorPort_PWM()`，确实会更新TIM3 CCR1。
- `EN`取自软件`enableAllowed`；`DRIVE_EN`取自软件`driveEnabled`；均不是驱动器EN反馈。

因此PB10不能使能的直接软件原因是**正式启动锁和端口层锁共同保持禁用**，而非没有收到PWM指令。EN接COM不改变软件EN变量。

本次按用户明确授权新增独立DEBUG路径，没有把`MOTOR_HW_VERIFIED`改为1，也没有删除NORMAL联锁。

Git检查仍返回`not a git repository`，未初始化或操作其他仓库。本轮修改前独立备份了1098个文件，并记录和验证SHA256。CubeMX只读IOC检查工具返回错误，因此配置核对使用实际IOC文本、源码及Keil文件；未执行工程生成。

## 2. 硬件及引脚

主控STM32F103CBT6、LQFP48；Keil目标STM32F103CB，ARMCC 5.06 update 5 build 528。USB CDC使用PA11/PA12，测速及PWM保持原配置。

| 引脚 | 用户已确认连接 | 程序功能/电平 |
|---|---|---|
| PA6 | 经S8050到SV | TIM3_CH1，PWM1高有效，约1kHz，指令设置PA6高电平占空比 |
| PB10 | 直接到EN | 推挽输出；1=禁用请求，0=使能请求 |
| PB0 | 直接到F/R | 推挽输出；0=FWD请求，1=REV请求，保持原极性 |
| PB1 | 直接到BRK | DEBUG为推挽输出；0=刹车请求，1=释放请求 |
| PA0 | SPEED，经现有反馈电路 | TIM2_CH1输入捕获；原始/平均频率、RPM、有效位与错误计数保留 |

这些引脚及极性采用用户已有实测和本轮明确确认；不代表本次已经测量驱动器端电压、复位瞬间行为、S8050波形或SPEED电气参数。

## 3. DEBUG和NORMAL的区别

编译开关位于`Core/Inc/motor_config.h`：

```c
#ifndef MOTOR_DEBUG_MODE
#define MOTOR_DEBUG_MODE 1
#endif
```

| 行为 | DEBUG（1，本次默认） | NORMAL（0） |
|---|---|---|
| HW_VERIFIED | 真实配置仍为0，不被调试模式改写 | 保留原验证条件 |
| EN=1 | 明确人工命令直接请求使能；先将PWM恢复100 | 仅进入READY，需硬件验证和独立停转等条件 |
| START | EN=1的兼容入口，同样恢复PWM100 | 保持原START状态机和检查 |
| EN=0/STOP | 立即撤销使能请求、PWM100、保留当前刹车；无故障时DISABLED | 保持原禁用/停止状态机，STOP可能等待停转并超时故障 |
| DIR/FR | 使能中拒绝；改变方向需一次人工停转确认 | 保持先停止、独立停转确认后换向，不自动重启 |
| BRK=1 | 使能中拒绝；需人工确认停转后施加 | 保持正式的先停转再刹车路径 |
| BRK=0 | 禁用状态下释放，始终不自动使能 | 保持原硬件验证等条件 |
| SPEED | 仅观察；超时/异常仍如实上报，不作为DEBUG测速故障停机依据 | 保留NO_SPEED、SPEED_ANOMALY保护 |
| GPIO模式/故障、RX溢出、USB断开 | 相关保护仍生效，异常撤销EN请求 | 保持原保护 |
| CONFIRM_STOP | 操作者确认，仅置DEBUG_STOP_ACK；不是硬件反馈 | 返回ERR DEBUG_ONLY，不替代独立停转 |

DEBUG下不因缺失SPEED而自动停止电机，这是本次明确授权的调试行为。它不具备NORMAL的完整运行保护；用户需保留人工断电措施。

## 4. 安全初始状态及PWM处理

DEBUG上电初始化顺序为：先预置PB10高电平，再配置EN输出；PB1在设置输出模式前预置释放电平1；PB0请求FWD；PWM=100、CCR1=1000；使能许可与输出请求均为0，状态DISABLED。

| 项目 | DEBUG上电/复位后的程序请求 |
|---|---|
| PB10 | 高，禁用 |
| PB0 | 低，FWD |
| PB1 | 高，释放刹车；不会与使能同时自动发生 |
| PA6 | PWM100，恒高，沿用既有最小SV端 |
| EN / DRIVE_EN | OFF / 0 |
| DEBUG_STOP_ACK / STOP_CONFIRMED | 0 / 0 |
| HW_VERIFIED | 0 |

选择“EN禁用、刹车释放”是为避免MCU复位时对仍可能滑行的转子盲目施加刹车，延续原有策略。**禁用请求不是机械停止证明；输出模式建立前的复位高阻阶段、电机滑行和实际驱动器响应仍需验证。**

`EN=0`及`STOP`先写PB10高，再把PWM恢复100。不会自动改变方向或施加刹车，也不会因为RPM=0/TIMEOUT就声称停转。

禁用时可以发送任意合法PWM值测试波形，但下一次`EN=1`/`START`会丢弃这个测试值：先写PWM100，再触发TIM3更新事件提交CCR预装载值，最后才拉低PB10。这样不会把禁用期间例如PWM0的高转速目标直接带入使能。更新事件仅用于DEBUG使能前提交，未改变PSC、ARR或原PWM公式；会重新开始该次PWM周期。

`EN=1`还要求：无故障、刹车请求为释放、状态DISABLED、EN输出锁存为禁用、GPIO模式正确、USB已配置且稳定至少500ms。重复使能返回ERR STATE，不在运行中悄悄重置当前PWM。

100是既有调速关系的最小端，不等于已测量确认的安全低速或停转。程序没有自动启动；实物低速测试仍需先测PA6/SV及驱动器响应，由用户逐条手动操作。

## 5. 实际命令及返回

命令区分大小写，不加空格；通常使用CRLF发送，CR或LF单独也支持。只有兼容`hello`可以不加结束符。保留原`FR=0|1`并新增直观的`DIR=FWD|REV`别名。

| 准确命令 | DEBUG实际行为/主要返回 |
|---|---|
| `hello` | `OK hello` |
| `HELP` | 显示当前模式、真实命令、PWM端点、人工确认及STOP语义 |
| `STATUS` | 完整状态；包含MODE及输出锁存字段 |
| `PWM=0`至`PWM=100` | 更新PA6占空比，不自动使能；合法时`OK PWM=n` |
| `EN=1` | 通过基本检查后直接请求使能，强制PWM100；例如`OK EN=ON DRIVE_EN=1 STATE=RUNNING PWM=100 EN_GPIO=0` |
| `EN=0` | 立即执行禁用及PWM100；通常`OK EN=OFF DRIVE_EN=0 STATE=DISABLED PWM=100 EN_GPIO=1` |
| `START` | EN=1的兼容入口；`OK START STATE=RUNNING DRIVE_EN=1 PWM=100 BRK=OFF` |
| `STOP` | 撤销EN、PWM100、刹车状态不变；例如`OK STOP STATE=DISABLED DRIVE_EN=0 PWM=100 BRK=OFF` |
| `CONFIRM_STOP` | 仅在软件请求禁用、EN锁存为高且GPIO模式正常时接受；`OK CONFIRM_STOP DEBUG_STOP_ACK=1 STOP_CONFIRMED=0 SOURCE=OPERATOR` |
| `DIR=FWD` / `FR=0` | 请求PB0低；实际改变方向前需人工确认 |
| `DIR=REV` / `FR=1` | 请求PB0高；实际改变方向前需人工确认 |
| `BRK=1` | 禁用且人工确认停转后PB1低；`OK BRK=ON STATE=DISABLED` |
| `BRK=0` | 禁用时PB1高、释放；`OK BRK=OFF STATE=DISABLED`，不会使能 |
| `CLEAR_FAULT` | 对允许恢复的故障，需禁用、人工确认、USB稳定等条件；成功后仍DISABLED |

在FAULT中`EN=0`/`STOP`仍执行撤销使能，但保留FAULT状态；若GPIO模式异常无法保证正常控制，会返回ERR FAULT。GPIO/TIMER/INIT故障不能用CLEAR_FAULT清除，需排查后复位。

常见拒绝原因：

| 返回 | 原因/处理 |
|---|---|
| `ERR DRIVE_ENABLED CMD=DIR`等 | 输出仍请求使能，拒绝换向、刹车或人工停转确认；先EN=0/STOP并真实观察停转 |
| `ERR MANUAL_STOP_REQUIRED CMD=DIR`等 | 缺少本次改变方向/施加刹车所需的人工确认 |
| `ERR BRAKE_ACTIVE CMD=EN` | 刹车保持，先在禁用状态明确释放 |
| `ERR USB_UNSTABLE CMD=EN` | USB尚未配置稳定500ms |
| `ERR STATE` / `ERR FAULT` | 当前状态不允许，未隐瞒拒绝 |
| `ERR RANGE` / `ERR INVALID_VALUE` / `ERR UNKNOWN_COMMAND` | 指令取值或语法错误；不改变输出 |
| NORMAL中的`ERR HW_UNVERIFIED` | 正式硬件锁未通过；DEBUG命令不能解除 |

### 人工停转确认规则

`CONFIRM_STOP`必须由操作者实际观察、确认电机停止后发送。不能根据RPM=0、无脉冲、TIMEOUT、灯熄灭或未定义的ALM状态自动发送。

确认只记在独立的`DEBUG_STOP_ACK`，绝不写`STOP_CONFIRMED`或`HW_VERIFIED`。一次确认用于下一次实际换向或施加刹车后立即消耗。使能、禁用/STOP、故障和USB失联均清除确认，避免跨运行或跨会话沿用。

相同方向/刹车请求在禁用时是无动作的成功返回，不消耗确认；使能期间即使重复相同方向或刹车请求也会拒绝。释放刹车不要求人工停转确认，但始终要求禁用，且不自动重启。

### 换向示例（仅在操作者观察确认停转之后继续）

```text
EN=0
```

人工观察确认转子真正停止后，再发送：

```text
CONFIRM_STOP
DIR=REV
STATUS
```

这只改变方向请求，不启动电机。再次实际改变方向需新的CONFIRM_STOP。不要将包含停转确认和启动的多行脚本当作自动停转检测。

## 6. STATUS字段的含义

保留原主要字段及顺序，在尾部追加新字段。典型DEBUG初始字段片段为：

```text
PWM=100,DIR=FWD,BRK=OFF,EN=OFF,DRIVE_EN=0,STATE=DISABLED,...,HW_VERIFIED=0,STOP_CONFIRMED=0,...,MODE=DEBUG,EN_GPIO=1,BRK_GPIO=1,DEBUG_STOP_ACK=0
```

| 字段 | 实际来源及限制 |
|---|---|
| MODE | 编译模式DEBUG/NORMAL，不可用串口在线切换 |
| EN | 软件使能许可；DEBUG使能成功时为ON；NORMAL的ON只表示READY许可 |
| DRIVE_EN | 软件驱动输出请求，不能证明驱动器已接受 |
| EN_GPIO | GPIOB ODR的PB10锁存值0/1，不是EN端电压或驱动器反馈 |
| BRK_GPIO | PB1为推挽输出时显示ODR 0/1；锁定NORMAL输入模式显示INPUT |
| BRK | 可控制模式中的软件刹车请求；NORMAL未验证时保留UNKNOWN，不是端电压测量 |
| PWM | 软件PA6占空比值；OK回包不替代PA6/SV实测 |
| STATE | 软件控制状态；DEBUG RUNNING仅表示已请求使能，不证明电机转动 |
| DEBUG_STOP_ACK | 操作者的停转声明，非硬件检测 |
| STOP_CONFIRMED | 原正式独立停转路径的结果，DEBUG不借人工声明置1 |
| HW_VERIFIED | 真实编译配置，本次仍为0 |
| SPEED_STATUS/VALID、CAP_ERRORS | 原测速状态、有效位及累计捕获错误，全部保留 |

状态缓冲仍为384字节；最大捕获计数等测试场景行长282字节，未截断。自动状态保持500ms周期及状态/故障变化上报；USB接收回调只入队，主循环处理命令，回复优先于自动状态，TX忙时保留缓冲。未改USB CDC收发实现。

命令经USB队列和主循环解析后才执行；“立即禁用”指解析执行时不等待测速或停止状态机，不能替代独立断电措施。SSCOM关闭窗口不一定解除USB配置；失联保护依据USB设备配置状态，不是“串口窗口是否打开”。

## 7. PA6 PWM与SPEED测速

TIM3仍为72MHz定时器时钟、PSC=71、ARR=999，频率1kHz。公式保持：

```text
CCR1 = ((ARR + 1) × duty + 50) / 100
```

| PWM命令 | CCR1 | PA6波形 |
|---|---:|---|
| 0 | 0 | 恒低；既有协议的最大调速端，不能当作低速 |
| 25 | 250 | 25%高电平、1kHz |
| 50 | 500 | 50%高电平、1kHz |
| 75 | 750 | 75%高电平、1kHz |
| 100 | 1000 | 恒高；既有协议的最小调速端，不等同于已确认停转 |

0/100端点无周期边沿，仪表显示频率0并不能证明PWM失效。软件未加入`100-duty`反相；SV方向来自既有S8050及驱动器链路，必须在实物上复核。

PA0/TIM2仍为上升沿捕获、1MHz计数、65536计数溢出扩展、原滤波/超时与错误处理。默认PPR=6、5点平均；RPM=Hz×60/PPR，PPR还需与实物确认。DEBUG不把TIMEOUT变成有效速度，也不清除CAP_ERRORS。SPEED端OC上拉、电压及信号质量未在本次测量。

## 8. 文件与函数修改清单

| 文件 | 主要修改 |
|---|---|
| `Core/Inc/motor_config.h` | 新增MOTOR_DEBUG_MODE=1、合法值检查、DEBUG最小SV端常量；保留HW_VERIFIED=0 |
| `Core/Inc/motor_control.h` | 人工确认/使能中拒绝/模式错误类型；独立debugStopAck字段和确认API |
| `Core/Src/motor_control.c` | Motor_Init、SetEnable、Start、Stop、SetDirection、SetBrake、Service、ClearFault按编译模式分派；原NORMAL实现保留 |
| `Core/Inc/motor_debug.h`、`Core/Src/motor_debug.c`（新增） | 独立人工控制、一次停转声明、最小SV使能、停机、USB及故障处理 |
| `Core/Inc/motor_port.h`、`Core/Src/motor_port.c` | DEBUG开放GPIO输出；PB1预置释放后配置输出；ODR状态读取；使能前PWM预装载提交 |
| `Core/Src/motor_protocol.c` | MODE/锁存/人工确认状态；DIR别名、CONFIRM_STOP；真实HELP、清晰拒绝原因及使能后PWM回包 |
| `MDK-ARM/STM32_USB_PWM_Test.uvprojx` | 仅加入motor_debug.c到原Core源文件组；原目标与工具链不变 |
| `work/Run-MotorTests.ps1` | 原测试显式编译NORMAL，增加新模块以避免默认DEBUG混入回归 |
| `work/motor_tests/test_motor.c`、`stm32f1xx_hal.h` | NORMAL模式隔离断言，PB1预置与EN前CCR提交顺序模拟 |
| `work/Run-DebugTests.ps1`、`work/motor_tests/test_debug.c`（新增） | DEBUG功能、拒绝操作、故障与协议测试；同时运行NORMAL回归 |
| 根目录本说明（新增） | 模式、命令、构建及人工验证说明 |

共修改10个现有文件、新增4个源码/测试文件及本说明。`main.c`、`tim.c`、`gpio.c`、USB收发文件、SPEED模块、IOC、启动文件和链接区域未改；没有重建CubeMX工程。IOC仍保留正式锁定时PB1输入配置，实际模式选择由既有`MotorPort_GPIOInit()`适配层执行。

完整统一差异为`DEBUG模式_修改.patch`；独立备份和逐文件哈希为同一交付目录下的ZIP及JSON。

## 9. 软件测试与Keil编译结果

主机测试使用实际控制、端口、协议、测速代码和现有CDC接收实现，HAL/USB/寄存器由内存模拟；没有打开任何实物COM口。

- DEBUG：默认EN高/BRK释放，PWM不触发使能，EN=1恢复PWM100且先提交CCR再使能，重复使能拒绝，EN=0/STOP立即禁用，带使能拒绝换向/刹车，人工确认一次消耗、断线/故障后失效，施加与释放刹车、刹车保持时禁止使能。
- DEBUG：TIMEOUT/捕获异常仍可观察，不假造停转；USB断线故障、重连不自启动、真实接收队列溢出停机、GPIO/TIMER故障、紧急关闭、故障复位后保持禁用。
- 协议：原PWM五档、大小写与错误值、CR/LF/CRLF、分包/合包、超长行、TX忙、状态长度等。
- NORMAL：锁定、BRK低有效、BRK高有效及USB配置测试4组全部通过，另有极对数测试通过；原独立停转与运行反馈保护保留，CONFIRM_STOP在NORMAL明确被拒绝，DIR别名保留原条件。

日志为`Test_DebugMode.log`及`Test_MotorControl.log`。重新运行方法：在工程目录运行`work/Run-DebugTests.ps1`，使用机器现有GCC，不进行硬件操作。

使用`C:\Keil_v5\UV4\UV4.exe`对原Keil目标执行`-r`全量重建，并等待进程结束。构建在保持完整相对目录结构的工程副本中进行，以避免覆盖原工程旧产物；最终同步后的源码与DEBUG构建副本逐字节核对。NORMAL验证副本仅在目标Define中额外覆盖`MOTOR_DEBUG_MODE=0`，源码相同。

| 构建 | Errors | Warnings | Code / RO / RW / ZI（字节） | AXF/HEX |
|---|---:|---:|---|---|
| DEBUG | 0 | 0 | 21908 / 1412 / 484 / 9908 | 均生成 |
| NORMAL | 0 | 0 | 22028 / 1328 / 508 / 9908 | 均生成 |

两次进程退出码均为0，Keil报告各约3秒；实际命令和进程耗时在各自`Build_Process.json`中。HEX所有记录校验和、EOF、Flash范围、RAM初始栈及复位向量检查通过；AXF为ARM ELF32。MAP确认DEBUG链接MotorDebug_Enable等手动控制函数，NORMAL不链接这些函数并仍链接MotorPort_IndependentStop。

交付目录：

```text
C:\Users\17156\Documents\Codex\2026-10-20\stm32-en-pwm-stm32-stm32f103cb-hal\outputs\debug_mode
```

其中`build/DEBUG/STM32_USB_PWM_Test.hex`是本轮DEBUG验证产物，`build/NORMAL/`为正式锁定版本的隔离验证产物。每个目录附AXF、MAP、SCT、原始Keil日志及命令记录。**桌面原工程MDK输出目录中的历史AXF/HEX没有被替换，不能把它们误当成本轮DEBUG构建。**

## 10. 用户人工烧录后的GPIO空载验证

可以进入这个验证阶段，但本次不会自动烧录。先让驱动器动力与电机运行隔离，GPIO测试以不可能驱动电机的条件进行；保留STM32与测量仪表所需供电。由用户自行确认仪表接地和测试连接，不在本次自动改变线路。

1. 用户明确决定烧录后，使用上述**DEBUG目录中的HEX**；复位，SSCOM发送HELP和STATUS。应显示MODE=DEBUG、HW_VERIFIED=0、EN=OFF、DRIVE_EN=0、EN_GPIO=1、BRK_GPIO=1。
2. 测PB10/PB0/PB1，应分别为高/低/高（相对于STM32地）。这一步应测实际引脚；串口ODR值不能替代仪表。
3. 在动力隔离条件下发送PWM=50：PA6约1kHz、50%高电平；PB10保持高。发送PWM=100：PA6恒高，仍禁用。
4. USB稳定500ms后，逐条发送EN=1、STATUS。PB10应低，PWM应被恢复100、DRIVE_EN=1；随后发送EN=0，PB10应立即高、PWM100。此步骤仅为空载GPIO验证，不能由回包推断驱动器物理使能正常。
5. 人工确认实际停止（空载情况下确认没有电机运动），发送CONFIRM_STOP，再DIR=REV：PB0应高且EN保持高。直接DIR=FWD应被MANUAL_STOP_REQUIRED拒绝；再次确认后可切回。
6. 禁用并人工确认后，发送CONFIRM_STOP、BRK=1：PB1应低。EN=1应被BRAKE_ACTIVE拒绝。BRK=0应使PB1高，EN仍高。
7. 空载EN=1后发DIR=REV或BRK=1：应报DRIVE_ENABLED且不改相应引脚。发STOP：PB10高、PWM100、刹车不变、状态DISABLED。确认单独设置PWM、释放刹车或重连USB均不会自动使能。

GPIO实测不符合预期时停在此阶段，核对固件MODE、烧录文件、引脚及共地；不要继续电机测试。

## 11. 后续电机低速测试前置条件

GPIO空载检查通过之后，仍需确认PA6与S8050输出/SV端的实际电平及反相关系、PB10/EN禁用与使能电平、PB1/BRK释放与刹车电平、复位/掉电状态、反馈电路和机械安全条件。

不能仅凭PWM100的软件约定认定实际安全低速。先核实最小SV端物理效果，保留可立即人工断电的措施，再由用户另行决定电机试验并逐条发送命令。使能时PWM始终重置100；如需调速，应在使能后根据测量结果逐步、手动设置，不能把PWM0当低速起点。

停机使用EN=0或STOP先撤销使能，转子可能继续滑行；实际停止由操作者观察确认。需要换向或施加刹车时再发送CONFIRM_STOP，不依赖RPM=0/TIMEOUT。SPEED作为观察，不能指望DEBUG因无反馈自动保护。ALM未接入本次代码，其语义及电气行为仍未确认。

## 12. 恢复正式联锁

将`Core/Inc/motor_config.h`中的`MOTOR_DEBUG_MODE`改为0，并确认Keil目标没有额外的同名Define覆盖，然后执行Rebuild。STATUS应显示MODE=NORMAL。

该操作恢复原安全联锁，不表示正式启动条件已完成。`MOTOR_HW_VERIFIED`仍为0，独立停转弱函数仍返回0；因此NORMAL仍会拒绝使能/启动。只有后续真实硬件验证及独立停转实现完成后，才能按正式流程评估配置，不能把人工CONFIRM_STOP当作正式反馈。

尚未完成：实际GPIO波形、电气兼容、复位时序、驱动器端反馈、SV速度对应关系、SPEED精度与PPR、负载运行、ALM功能、独立停转检测及正式硬件验证。本次软件交付完成不等于实物功能已通过。

## 附录：两种模式的原始Keil结果

DEBUG

```text
*** Using Compiler 'V5.06 update 5 (build 528)', folder: 'C:\Keil_v5\ARM\ARMCC\Bin'
Rebuild target 'STM32_USB_PWM_Test'
assembling startup_stm32f103xb.s...
compiling motor_protocol.c...
compiling motor_control.c...
compiling motor_speed.c...
compiling motor_debug.c...
compiling stm32f1xx_hal_pcd_ex.c...
compiling usbd_desc.c...
compiling tim.c...
compiling usb_device.c...
compiling usbd_conf.c...
compiling stm32f1xx_hal_gpio_ex.c...
compiling stm32f1xx_it.c...
compiling stm32f1xx_hal_msp.c...
compiling stm32f1xx_ll_usb.c...
compiling stm32f1xx_hal_rcc_ex.c...
compiling gpio.c...
compiling motor_port.c...
compiling stm32f1xx_hal_gpio.c...
compiling stm32f1xx_hal.c...
compiling stm32f1xx_hal_rcc.c...
compiling stm32f1xx_hal_pcd.c...
compiling usbd_cdc_if.c...
compiling main.c...
compiling stm32f1xx_hal_dma.c...
compiling stm32f1xx_hal_cortex.c...
compiling stm32f1xx_hal_pwr.c...
compiling stm32f1xx_hal_flash_ex.c...
compiling stm32f1xx_hal_flash.c...
compiling stm32f1xx_hal_exti.c...
compiling system_stm32f1xx.c...
compiling usbd_core.c...
compiling usbd_ioreq.c...
compiling usbd_ctlreq.c...
compiling usbd_cdc.c...
compiling stm32f1xx_hal_tim_ex.c...
compiling stm32f1xx_hal_tim.c...
linking...
Program Size: Code=21908 RO-data=1412 RW-data=484 ZI-data=9908  
FromELF: creating hex file...
"STM32_USB_PWM_Test\STM32_USB_PWM_Test.axf" - 0 Error(s), 0 Warning(s).
Build Time Elapsed:  00:00:03

```

NORMAL

```text
*** Using Compiler 'V5.06 update 5 (build 528)', folder: 'C:\Keil_v5\ARM\ARMCC\Bin'
Rebuild target 'STM32_USB_PWM_Test'
assembling startup_stm32f103xb.s...
compiling motor_debug.c...
compiling motor_speed.c...
compiling motor_protocol.c...
compiling motor_control.c...
compiling main.c...
compiling usb_device.c...
compiling stm32f1xx_it.c...
compiling stm32f1xx_hal.c...
compiling motor_port.c...
compiling tim.c...
compiling stm32f1xx_hal_gpio_ex.c...
compiling gpio.c...
compiling stm32f1xx_hal_pcd_ex.c...
compiling usbd_desc.c...
compiling usbd_cdc_if.c...
compiling stm32f1xx_hal_msp.c...
compiling stm32f1xx_hal_rcc_ex.c...
compiling stm32f1xx_hal_rcc.c...
compiling stm32f1xx_hal_pcd.c...
compiling usbd_conf.c...
compiling stm32f1xx_hal_dma.c...
compiling stm32f1xx_hal_gpio.c...
compiling stm32f1xx_ll_usb.c...
compiling stm32f1xx_hal_cortex.c...
compiling stm32f1xx_hal_pwr.c...
compiling stm32f1xx_hal_flash_ex.c...
compiling stm32f1xx_hal_flash.c...
compiling system_stm32f1xx.c...
compiling stm32f1xx_hal_exti.c...
compiling usbd_ctlreq.c...
compiling usbd_ioreq.c...
compiling usbd_core.c...
compiling usbd_cdc.c...
compiling stm32f1xx_hal_tim_ex.c...
compiling stm32f1xx_hal_tim.c...
linking...
Program Size: Code=22028 RO-data=1328 RW-data=508 ZI-data=9908  
FromELF: creating hex file...
"STM32_USB_PWM_Test\STM32_USB_PWM_Test.axf" - 0 Error(s), 0 Warning(s).
Build Time Elapsed:  00:00:03

```
