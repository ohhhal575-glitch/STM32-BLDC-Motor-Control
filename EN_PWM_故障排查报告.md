# EN与PWM故障排查报告

检查日期：2026-10-20（Asia/Shanghai）。

实际工程：`C:\Users\17156\Desktop\电机调试\sv调试\STM32_USB_PWM_Test`。

结论范围：源码确认、Keil编译确认、主机模拟测试；未烧录、未连接调试器、未控制实物串口、未启动电机、未改变接线。**启动修复尚未完成，硬件确认及独立停转检测仍是前置条件。**

## 1. 故障现象及本次用户补充

用户发送 `PWM=100`，收到 `OK PWM=100`，但电机不能按预期调速。用户提供的状态为：

```ini
FREQ=0.00
RPM=0
FREQ_AVG=0.00
RPM_AVG=0
PWM=100
DIR=FWD
BRK=UNKNOWN
EN=OFF
DRIVE_EN=0
STAT=DISABLED
SPEED_VALID=0
SPEED_STATUS=TIMEOUT
FAULT=NONE
HW_VERIFIED=0
STOP_CONFIRMED=0
CAP_ERRORS=10
```

实际源码状态字段拼写为 **`STATE=DISABLED`**，不是 `STAT=DISABLED`。如果原始日志确实使用STAT而不是整理时省略字母，需要确认板内固件是否与本次工程一致；本次未读取Flash，不能确认板内版本。

用户随后确认：EN单接PB10时不使能，接COM时使能；EN低电平使能；FR与BRK直接连接、未经过S8050；BRK低电平刹车。用户还描述断电时指示灯由绿变红后熄灭，并发现ALM端口。

上述为用户报告的实物现象，未由本次工具实测。尚未明确确认FR/BRK是否分别接PB0/PB1，也未提供独立停转信号的接线和定义。ALM未接入本工程的检测代码，不能凭端口名称或灯色把它当成停转确认。

## 2. 根因分析

### 2.1 已证实的源码原因

1. **EN=OFF是软件许可状态。** `motor_protocol.c:19`输出`m->enableAllowed`。静态对象`motor_control.c:6`中的该成员在`Motor_Init()`及`DriveOff()`清零。EN接COM不会修改该变量。
2. **当前工程有启动硬件锁。** `motor_config.h:6`为`MOTOR_HW_VERIFIED=0`。`Motor_SetEnable(1)`和`Motor_Start()`都会返回`HW_UNVERIFIED`；没有串口命令能解除该编译配置锁。`MotorPort_Enable()`还会强制向PB10写高电平，表示禁用请求。结合用户确认的EN低有效，单接PB10不使能与代码一致。
3. **存在第二个无法满足的启动条件。** `motor_port.c:75`的弱函数`MotorPort_IndependentStop()`固定返回0，实际AXF链接的也是这个实现；`STOP_CONFIRMED`不能成立。即便只把硬件锁改成1，`EN=1`仍会因未确认停转而失败。不能删掉这个条件强行启动。
4. **PWM指令没有丢在软件变量里。** `Motor_SetPWM()`直接调用`MotorPort_PWM()`写TIM3 CCR1。当前DISABLED允许设置PWM，不会每轮强制覆盖它。
5. **PWM=100是PA6的100%高电平，不是“电机100%速度”。** 当前HELP明确标注`PWM=0 maximum,100 minimum`。软件计算沿用旧版验证文档中的关系，不包含`100-duty`反相；用户描述的S8050链路是否完全符合这个速度方向，仍需测量。
6. **BRK未知有两个层面。** 修改前极性宏为-1；同时状态格式化只要`MOTOR_HW_VERIFIED=0`就输出UNKNOWN。本次根据用户确认修正极性宏为0，但保持锁定，因此BRK仍会显示UNKNOWN，PB1仍保持输入状态。

因此，当前问题首先是**现有版本的启动联锁未完成所需的硬件实现与验证**，以及对PWM=100和软件EN字段含义的误解；没有发现“PWM命令只更新变量、不写CCR1”的缺陷。用户所述“电机不能调速”的完整物理根因仍需验证EN/BRK/SV实际电平和板内固件版本，不能仅凭源码断言全部硬件正常。

### 2.2 推测与待确认

- PA6、S8050输出、驱动器SV端的实际波形及占空比方向尚未测量。
- PB10是否确实达到驱动器EN所需的禁用/使能电平、是否共地、复位时的电平状态未测量。
- PA0配置为无内部上下拉输入，TIM2输入滤波为0。如果SPEED为OC且没有合适外部上拉，可能没有有效反馈或出现噪声，但当前不能认定这就是CAP_ERRORS的原因。
- ALM的定义、输出电路、有效电平、供电及故障时行为未知；不能将“无报警”默认等价于“转子停止”。
- 没有独立停转检测的接线与实现证据。灯在断电后熄灭不等于已经获得可供MCU采样、经过验证的停转信号。
- 实际测速每转脉冲数需要确认；当前软件默认2极对、PPR=6。

## 3. 实际配置与检查范围

已读取`main.c`、`tim.c`、`gpio.c`、USB CDC实现及头文件，以及`motor_config.h`、`motor_control.*`、`motor_port.*`、`motor_protocol.*`、`motor_speed.*`、`speed_capture.h`、中断/MSP代码、IOC和Keil项目。

| 项目 | 实际配置及依据 |
|---|---|
| MCU | IOC为STM32F103CBT6、LQFP48；Keil选STM32F103CB，宏STM32F103xB |
| 固件包 | IOC为STM32Cube FW_F1 V1.8.7；HAL源码版本1.1.10 |
| 时钟 | HSE_VALUE=8MHz，PLL×9，HCLK=72MHz，APB1=36MHz，APB1定时器=72MHz，USB=48MHz |
| PA6 | TIM3_CH1，GPIO_MODE_AF_PP，PWM1、高有效，无TIM3重映射调用 |
| TIM3 | PSC=71、ARR=999，频率72MHz/72/1000=1kHz；初始Pulse=1000 |
| PA0 | TIM2_CH1，GPIO_MODE_INPUT、NOPULL，上升沿捕获，滤波0 |
| TIM2 | PSC=71、ARR=65535，1MHz计数；TIM2_IRQn优先级0；软件扩展溢出 |
| PB10 | 工程EN输出，推挽、低速、无上下拉；先预置高，再设置输出模式 |
| PB0 | 工程FR输出，推挽、低速；低为FWD请求，高为REV请求；物理接线待确认 |
| PB1 | 工程BRK端；当前锁定配置下为输入、无上下拉；未读回；物理接线待确认 |
| USB | PA11/PA12，USB CDC；USB中断优先级0，与TIM2同级；不是USART引脚串口 |
| 调试 | 保留SWD、关闭JTAG；启动文件startup_stm32f103xb.s |
| 存储区 | Flash 0x08000000/0x20000；RAM 0x20000000/0x5000 |

IOC与源码中PB1锁定输入、PB10高电平预置一致。本次仅调用CubeMX的只读IOC检查工具，其返回工具错误，无有效结果；上述IOC结论来自直接读取文件并与源码/Keil交叉核对，未重新生成工程。

Git只读检查结果：`fatal: not a git repository (or any of the parent directories): .git`。未初始化Git，未搜索或操作其他仓库，未执行重置、清理或覆盖用户修改的命令。

## 4. EN状态检测与状态机的真实含义

### 4.1 三种状态必须分开

| 串口字段/函数 | 来源 | 能证明什么 |
|---|---|---|
| EN | `MotorData.enableAllowed`，`motor_protocol.c:19` | 软件是否允许执行START；ON也不代表已经输出使能 |
| DRIVE_EN | `MotorData.driveEnabled` | 软件是否记录已执行使能输出请求；不是GPIO读回或驱动器反馈 |
| HW_VERIFIED | 编译宏`MOTOR_HW_VERIFIED` | 开发配置声明；不是在线硬件自检 |
| BRK | 锁定时固定UNKNOWN，否则来自`motor.brake` | 软件刹车命令记录，非实际刹车端电压 |
| STOP_CONFIRMED | `Motor_Service()`停转判定 | 需独立停转证明与测速条件持续成立；不是RPM=0即可成立 |
| `MotorPort_Healthy()` | portReady与GPIO CRL/CRH模式寄存器 | 验证GPIO模式，没有读取EN/BRK端电压 |

**当前没有读取驱动器EN实际电平的GPIO。** PB10是控制输出；代码没有EN反馈输入或针对EN的`HAL_GPIO_ReadPin()`/IDR判断。PB1虽然配置为输入，也没有被用于刹车状态采样。因此不能由状态串口确认驱动器物理使能或刹车状态。

### 4.2 变量定义、初始化及所有关键修改路径

- `motor_control.c:6`定义静态`MotorData motor`；结构定义在`motor_control.h:12`起。
- `Motor_Init()`（`:16`）清零对象，设DISABLED、brake=0、pwm=100、restartNeedsStop=1，再调用`DriveOff()`。
- `DriveOff()`（`:9`）写EN禁用、清除`driveEnabled/enableAllowed`、把PWM和CCR设为100对应值。初始化、开始停止、故障处理及清故障使用此路径。
- `Motor_SetEnable(1)`（`:62`）在无故障、HW_VERIFIED通过、brake=0、状态DISABLED/READY、所需停转确认通过后，将`enableAllowed=1`、状态置READY。此时**不执行物理使能**，`driveEnabled`仍为0。
- `Motor_Start()`（`:81`）额外检查USB已配置且稳定至少500ms、READY、软件许可、GPIO模式、停转条件，先写PWM，再请求EN有效，设`driveEnabled=1`和RUNNING。它仍没有反馈确认。
- `Motor_SetEnable(0)`：RUNNING/STOPPING进入停止流程；其他状态清除两个使能变量，READY转DISABLED。
- `Motor_SetBrake(0)`（`:120`）通过硬件锁等检查后禁用EN、清除两个使能变量、释放刹车并置DISABLED。
- `Motor_Service()`（`:139`）在等待换向停止成功且没有刹车时，也可将状态置READY并设置`enableAllowed=1`；不会自动启动。
- `Motor_EmergencyOff()`（`motor_port.c:76`）在异常处理直接写EN禁用和PWM=100；不依赖串口，不尝试未知高速刹车。致命异常中软件状态记录不应替代物理测量。

### 4.3 DISABLED、刹车与停转联锁

DISABLED从初始化进入；READY收到EN=0、释放刹车、成功清故障、停止完成且未等待换向、刹车稳定500ms等路径也可进入。通过`EN=1`可进入READY；`STOP`会进入STOPPING；方向/刹车请求通过检查后也可进入STOPPING；错误可进入FAULT。**本版本EN=1被硬件锁拒绝。**

`BRK=UNKNOWN`字符串本身不是条件。`Motor_SetEnable()`和`Motor_Start()`检查`motor.brake`及硬件验证锁；初始化时brake=0，但硬件锁仍阻止运行。不能把软件brake=0解释为物理刹车已释放。

停转条件（`motor_control.c:143–159`）为：

```text
IndependentStop为真
并且满足以下之一：
  有效测速RPM<=50，最后脉冲距今<=100ms；
  或测速状态TIMEOUT；
  或测速状态WAITING。
上述条件连续保持至少500ms，才置STOP_CONFIRMED=1。
```

现有`IndependentStop`恒为0，因此所有上述测速分支都不能单独证明停转。停止20秒仍不能确认会进入`FAULT=STOP_UNCONFIRMED`。当前固件仅发STOP不会凭空修好停转判定；没有可用的串口强制确认指令。

## 5. PWM从SSCOM到PA6的完整路径

```text
USB OUT → CDC_Receive_FS()（usbd_cdc_if.c:301）
  → 复制到1024字节RX队列，立即重装OUT端点
主循环 → CDC_ServiceRx_FS()（:415）
  → CDC_ConsumeReceivedData()（:384），CR/LF终止命令
  → CDC_ProcessCommand()（:375）
  → Motor_ExecuteCommand()（motor_protocol.c:31）
  → Motor_SetPWM()（motor_control.c:53）
  → 范围/FAULT/STOPPING/BRAKING检查
  → 写motor.pwm；调用MotorPort_PWM()（motor_port.c:64）
  → CCR1 = ((ARR+1)*duty+50)/100
  → __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_1,compare)
  → 已启动的TIM3_CH1 → PA6复用推挽输出
```

`main.c:109–116`初始化控制模块并调用`HAL_TIM_PWM_Start()`；失败会上报TIMER故障。当前`ARR=999`，所以PWM 0/25/50/75/100分别写CCR1 0/250/500/750/1000。PWM1高有效：中间值产生1kHz PWM，0为恒低，100为恒高；端点没有周期边沿，频率计读0不等于定时器失效。

`Motor_SetPWM()`在DISABLED/READY/RUNNING允许写PWM；在FAULT拒绝，在STOPPING/BRAKING拒绝。它不要求HW_VERIFIED、EN=ON或测速有效。**OK回包表示命令接受并执行寄存器写入路径，不证明引脚或驱动器端测量结果。** 早期初始化时若htim3.Instance不是TIM3，端口函数会直接返回；正常主循环是在TIM3初始化后才处理命令。

覆盖CCR1的实际路径：初始化/`DriveOff()`、故障处理、开始停止、`Motor_Start()`重写目标值以及致命错误的`Motor_EmergencyOff()`。未发现DISABLED每轮覆盖CCR1、周期PID覆盖CCR1、运行中调用PWM_Stop或关闭TIM3_CH1的应用代码。tim.c中的DeInit函数存在，但应用未调用。

### 5.1 测速是否会禁用PWM

- DISABLED时TIMEOUT不会阻止`PWM=`写CCR1，也不会单独产生NO_SPEED故障。
- RUNNING时若CAP_ERRORS相对启动时增加，立即报`SPEED_ANOMALY`并DriveOff。
- 启动3000ms后，若测速无效或最后脉冲早于本次启动，报`NO_SPEED`并DriveOff。
- 所以运行中反馈丢失会经故障路径把CCR1设回1000并禁用EN；不是直接停止PWM定时器。
- SPEED超时阈值1000ms；0频率/0RPM不能单独证明转子已停止。完全未收到边沿通常为WAITING；TIMEOUT来源是曾建立边沿后超时。
- CAP_ERRORS由过捕获、非递增时间戳、过短周期等异常递增，单纯超时不递增；累计10次不等于当前有10个故障。当前FAULT=NONE与禁用期间累计错误可以同时存在。

### 5.2 USB CDC解析与持续状态发送

- 命令区分大小写：PWM/EN/FR/BRK/START等必须大写，`hello`必须小写；不自动去空格。
- 支持CR、LF、CRLF；CRLF不会执行两次。`PWM=100`不带结束符会一直等待。`hello`有不带结束符兼容路径。
- 支持跨USB包/合并多命令；32字节行缓冲，超长行丢弃到换行并报错。
- 主循环每轮最多处理128字节。中断只入队，不执行电机命令或格式化。
- 状态每500ms或状态/故障变化时上报。TX优先发命令回复，再发最新一条状态；USBD_BUSY时不覆盖正在发送的缓冲。
- 接收不依赖周期状态发送完成，但回复队列空间不足时会暂停取RX字节；持续拥塞可造成RX溢出并触发COMM_OVERFLOW停机。未发现用户现有单条PWM回包能直接证明存在这种拥塞。

## 6. 最小修改与保留项

只在已确认信息范围内修改：

| 文件 | 位置 | 修改及原因 |
|---|---|---|
| `Core/Inc/motor_config.h` | 第8–10行 | 根据用户确认，将BRK有效GPIO从未知(-1)设为0；中文注释改为BRK直连、低有效 |
| `Core/Src/motor_port.c` | 第26行注释 | 删除“手册矛盾/驱动三极管基极”的过时表述，说明锁定期间仍维持输入模式 |
| 工程根目录`EN_PWM_故障排查报告.md` | 新文件 | 本报告 |

没有修改USB通信、PA6的PWM公式/频率、测速、换向、刹车流程、`HW_VERIFIED=0`、`STOP_CONFIRMED`条件、启动指令及状态协议。没有重新生成CubeMX工程。**该配置修正不构成开放启动的修复。** 当前BRK依旧UNKNOWN，EN依旧OFF是预期的软件状态。

原工程本来在启动时把PA6设为100%高电平并单独禁用EN；本次没有将100%设为默认电机运行。该电平在既有HELP中被定义为最小SV请求，物理效果必须验证；EN被外部接COM旁路时不能再靠软件EN字段判断是否禁用。

最小后续方案是先核实PB0/PB1实际接线、驱动器输入电气兼容与复位禁用行为，确定可验证的独立停转信号并实现`MotorPort_IndependentStop()`，之后才能基于真实证据评估硬件验证配置。不能通过把该函数改为恒真、把HW_VERIFIED硬编码为1或删除安全条件恢复转动。ALM是否适用目前没有证据。

## 7. 备份、差异与文件保护

修改前完整备份包含1097个文件、180536229字节，包括工程内历史备份和现有构建文件。ZIP逐文件SHA256复核及CRC检查通过。

交付目录：`C:\Users\17156\Documents\Codex\2026-10-20\stm32-en-pwm-stm32-stm32f103cb-hal\outputs`。

- `STM32_USB_PWM_Test_修改前完整备份.zip`：独立完整备份。
- `修改前文件清单_SHA256.json`：完整相对路径、大小、SHA256、备份哈希。
- `EN_PWM_最小修改.patch`：两个源码文件的统一差异。
- `编译与变更验证证据.json`：修改前后哈希、构建输入与产物校验。

复查修改前1097个文件，仅上述2个源码文件哈希发生预期变化；其余原有文件保持不变。本报告为新增文件。Keil构建在完整目录结构的验证副本中执行，全部源码、头文件、启动文件、uvprojx与原工程修正后版本逐字节核对一致。

## 8. Keil编译及可执行验证

实际工具：`C:\Keil_v5\UV4\UV4.exe`；目标`STM32_USB_PWM_Test`；ARMCC `V5.06 update 5 (build 528)`；设备包配置`Keil.STM32F1xx_DFP.2.4.1`。未更换器件、编译器、ABI、优化设置、启动文件或链接布局。

先调用现有`D:\AI-Embedded\scripts\Invoke-KeilBuild.ps1`；该次只返回过程摘要，没有有效日志/新产物，因此不计作编译成功。随后显式`Start-Process -Wait -WindowStyle Hidden`全量重建，并以实际日志和新产物验证结果。命令、退出码和耗时见`outputs/build/Keil_Rebuild_Process.json`。实际命令为：

```powershell
C:\Keil_v5\UV4\UV4.exe -r "C:\Users\17156\Documents\Codex\2026-10-20\stm32-en-pwm-stm32-stm32f103cb-hal\work\verification\STM32_USB_PWM_Test\MDK-ARM\STM32_USB_PWM_Test.uvprojx" -t "STM32_USB_PWM_Test" -o "C:\Users\17156\Documents\Codex\2026-10-20\stm32-en-pwm-stm32-stm32f103cb-hal\outputs\build\Keil_Rebuild.log"
```

结果：退出码0，进程耗时约6.99秒，Keil日志报告构建用时3秒；**0 Error(s), 0 Warning(s)**，链接成功并生成HEX。完整原始日志随附并追加在本报告末尾。

| 产物 | 大小 | 校验 |
|---|---:|---|
| `outputs/build/STM32_USB_PWM_Test.axf` | 760692字节 | ELF32、ARM；可由fromelf解析 |
| `outputs/build/STM32_USB_PWM_Test.hex` | 64663字节 | 1439条HEX记录校验和通过、EOF有效；22972字节数据均位于Flash范围 |
| `outputs/build/STM32_USB_PWM_Test.map` | 276826字节 | 检查关键函数、对象与交叉引用 |
| `outputs/build/STM32_USB_PWM_Test.sct` | 479字节 | Flash 128KB、RAM 20KB |

HEX数据地址0x08000000–0x080059BB；初始SP=0x200028B0，复位向量=0x080001D9，与MAP的Reset_Handler一致。ELF入口为ARM运行库`__main`的0x080000ED，与MAP一致；ELF入口和硬件复位向量用途不同。Code=21680、RO-data=1096、RW-data=508、ZI-data=9908，未超所选存储区。

MAP确认`Motor_SetPWM`、`MotorPort_PWM`、`Motor_SetEnable`、`Motor_Start`、`Motor_Service`、`Motor_ExecuteCommand`、`Motor_FormatStatus`、CDC接收服务以及`motor`和`htim3`均实际链接。fromelf确认独立停转弱函数的实际指令为`MOVS r0,#0; BX lr`，不是遗漏在构建之外的另一份实现。相关摘录为`outputs/build/IndependentStop_链接证据.txt`。

重新运行工程原有`work/Run-MotorTests.ps1`，4个模拟配置和极对数测试全部通过，日志为`outputs/Test_MotorControl.log`。覆盖PWM五档CCR值、锁定EN输出、严格协议/CR/LF/CRLF、分包、TX忙与RX溢出、测速溢出竞态、滤波、TIMEOUT、方向/刹车等待、USB断开及故障联锁。测试中的HW_VERIFIED覆盖和独立停转信号由主机模拟提供，只在测试可执行文件生效，未改变交付固件硬件锁，不能算硬件验证。

新AXF/HEX保存在本次交付目录；没有覆盖桌面原工程MDK目录内的旧构建产物，避免混淆来源。交付固件仍锁定，未经授权未烧录。

## 9. SSCOM真实支持的命令

除兼容`hello`外，均应加CR、LF或CRLF；不加空格、区分大小写。

| 命令 | 实际含义及本版本条件 |
|---|---|
| `hello` | 返回`OK hello`，可不加结束符 |
| `HELP` | 返回工程真实命令及PWM端点解释 |
| `STATUS` | 返回`OK STATUS ...`，字段名为STATE |
| `PWM=0`到`PWM=100` | 设置PA6高电平占空比；FAULT/STOPPING/BRAKING时拒绝；100是HELP约定的最小端，不能当成100%转速 |
| `EN=0` | 清软件使能许可并请求禁用；运行中进入停止流程；已禁用时返回OK且不必改PWM |
| `EN=1` | 仅进入READY、授予START许可；当前返回`ERR HW_UNVERIFIED CMD=EN` |
| `START` | 检查硬件锁、刹车、许可、READY、USB稳定、停转确认及GPIO后才请求使能；当前返回`ERR HW_UNVERIFIED CMD=START` |
| `STOP` | 禁用EN、PWM设100、进入STOPPING；需要停转证据完成。当前检测未实现，通常20秒后FAULT=STOP_UNCONFIRMED |
| `FR=0` / `FR=1` | FWD/REV请求；先停止确认再换向，不自动重启；当前被硬件锁拒绝 |
| `BRK=0` / `BRK=1` | 释放/施加刹车请求；施加前先停止确认，释放不重启；当前被硬件锁拒绝 |
| `CLEAR_FAULT` | 仅故障状态可用，且要硬件验证、停转、USB稳定等通过；GPIO/TIMER/INIT故障不能这样清除。当前不能作为解锁命令 |

不存在`ENABLE`、`RUN`、`HW_VERIFIED=1`、`STOP_CONFIRMED=1`或ALM设置命令，不应尝试以这些字符串解锁。

未来完成硬件验证及停转实现后，真实流程为确认释放刹车→EN=1（仅READY）→确认低速PWM目标→经用户确认执行START。当前版本不能靠这个流程恢复运行，本文没有要求现在执行START或解锁。

## 10. 人工验收步骤

| 顺序 | 操作与条件 | 预期现象 | 异常判断 |
|---|---|---|---|
| 1 | 用户先确认电机已安全停止；核对EN/FR/BRK/SPEED与COM实际接线。波形测试应由用户安排在驱动动力无法驱动电机的条件下进行 | 先获得真实停止和接线证据 | 仅RPM=0、灯熄灭或EN=OFF不能替代确认 |
| 2 | 使用现有板内固件在SSCOM发送`hello`、`HELP`、`STATUS`；STATUS加CRLF | 对应OK回包，记录原始完整状态及STATE字段 | 不回包先查USB/端口/换行；字段或HELP不同先核对板内版本 |
| 3 | 在不会驱动电机的测试条件下，发送`PWM=100`、`PWM=75`、`PWM=50`、`PWM=100`，均加CRLF | 各次返回准确OK；测试只针对解析及信号链 | FAULT/STOPPING/BRAKING拒绝是状态保护；OK不等于波形合格 |
| 4 | 同时用示波器测PA6；比较中间档及端点 | 75/50为1kHz、约75%/50%高；100为恒高；本次软件测试确认对应CCR750/500/1000 | 恒高端点频率读0是正常；中间档无波形再查板内版本、PA6/地线、定时器与复用 |
| 5 | 在动力隔离条件下测S8050输出及SV端，相对于驱动器COM记录幅度、极性、占空比 | 获得实际反相关系及驱动输入电平；与既有成功版本记录比较 | 不能仅根据PA6波形推断SV合格；此处不在未知条件下发送PWM=0尝试转动 |
| 6 | 读取PB10、EN端、BRK端实际电压并核对FR/PB0和BRK/PB1；记录复位/USB断开行为；提供独立停转来源 | 当前锁定配置PB10应为高禁用请求；PB1应是输入；软件仍HW_VERIFIED=0 | 物理EN已使能而软件显示OFF是反馈缺失/外部接线影响，不是软件自动检测成功；不要带着矛盾开放启动 |
| 7 | 解决独立停转实现、电气/复位验证及硬件配置后，另行取得用户烧录与低速启动授权 | EN=1只进READY，START才运行；采用实测确认的低速SV目标 | 未通过前不执行电机验收；不能假定PWM=0是低速 |
| 8 | 低速运行获授权后测PA0 SPEED幅度、周期、外部上拉及每转脉冲数；比较原始/平均频率、RPM和CAP_ERRORS | 两个合格边沿后有效；RPM=Hz×60/PPR，当前PPR=6 | 无信号/毛刺/超时按链路排查；运行3秒后无有效反馈会NO_SPEED停机；新捕获错误可能立即停机 |

不要求为完成前六步烧录本次固件；可先测试当前板内版本。后续若需要烧录，必须由用户明确授权，本次不会自动进行。

## 11. 尚未解决及最少补充信息

1. 明确FR是否接PB0、BRK是否接PB1；当前只有源码映射，用户“按要求连接”尚未给出具体引脚。
2. 提供BLD-300B该版本的端口定义/ALM说明及电气参数，或可核对的实测记录；现有软件没有ALM输入，不能用灯色直接实现停转确认。
3. 确定独立停转检测方案及信号，再在现有适配函数中实现。当前用户未提供这样的信号，不能安全解除联锁。
4. 测量PA6、S8050输出、EN和BRK实际电平，确认复位时驱动禁用行为、SPEED上拉和PPR。
5. 确认板内固件版本，特别是STATE/STAT差异。

已完成可独立执行的静态检查、备份、已确认BRK配置修正、真实Keil构建与软件验证。电机恢复运行仍待上述硬件条件；不能宣称故障彻底解决。

## 附录：实际Keil构建输出

```text
*** Using Compiler 'V5.06 update 5 (build 528)', folder: 'C:\Keil_v5\ARM\ARMCC\Bin'
Rebuild target 'STM32_USB_PWM_Test'
assembling startup_stm32f103xb.s...
compiling motor_speed.c...
compiling motor_protocol.c...
compiling motor_control.c...
compiling gpio.c...
compiling stm32f1xx_hal.c...
compiling usbd_desc.c...
compiling stm32f1xx_hal_msp.c...
compiling stm32f1xx_hal_gpio_ex.c...
compiling usb_device.c...
compiling usbd_cdc_if.c...
compiling main.c...
compiling stm32f1xx_it.c...
compiling stm32f1xx_hal_gpio.c...
compiling tim.c...
compiling stm32f1xx_hal_pcd_ex.c...
compiling motor_port.c...
compiling usbd_conf.c...
compiling stm32f1xx_hal_rcc_ex.c...
compiling stm32f1xx_ll_usb.c...
compiling stm32f1xx_hal_rcc.c...
compiling stm32f1xx_hal_dma.c...
compiling stm32f1xx_hal_pcd.c...
compiling stm32f1xx_hal_exti.c...
compiling stm32f1xx_hal_flash.c...
compiling stm32f1xx_hal_pwr.c...
compiling stm32f1xx_hal_cortex.c...
compiling stm32f1xx_hal_flash_ex.c...
compiling system_stm32f1xx.c...
compiling usbd_ioreq.c...
compiling usbd_ctlreq.c...
compiling usbd_core.c...
compiling usbd_cdc.c...
compiling stm32f1xx_hal_tim_ex.c...
compiling stm32f1xx_hal_tim.c...
linking...
Program Size: Code=21680 RO-data=1096 RW-data=508 ZI-data=9908  
FromELF: creating hex file...
"STM32_USB_PWM_Test\STM32_USB_PWM_Test.axf" - 0 Error(s), 0 Warning(s).
Build Time Elapsed:  00:00:03

```
