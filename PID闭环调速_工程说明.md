# PID闭环调速工程说明

## 1. 当前交付状态

工程继续使用STM32F103CB、HAL、Keil ARMCC 5.06 update 5 build 528。已实现基于SPEED反馈的PI调速，保留默认值为0的Kd。启动后为MANUAL，Kp/Ki/Kd均为0，不自动启动电机。

用户已确认“PA6 PWM占空比增大，转速降低”；因此采用反向PWM映射。指导书PPR为6，但没有独立校准；稳定PWM区间和可达RPM区间未测。交付配置为 `PID_CAL=0`：`PID=1`及非零`RPM=`返回 `ERR CALIBRATION_REQUIRED`。这是前置标定锁，不影响原手动控制。不可将模拟参数直接当成实物参数。

此次未烧录、未连接串口发送控制指令、未使能或启动实物电机。DEBUG硬件调试模式继续保留，`MOTOR_HW_VERIFIED=0`及NORMAL独立停转联锁未改变。PI标定锁和原正式安全锁相互独立，标定PI不等于完成正式安全验收。

## 2. 检查结论与原控制路径

| 项目 | 实际代码与结论 |
| --- | --- |
| PWM | `tim.c`：TIM3_CH1、PSC=71、ARR=999、PWM1、高有效；PA6复用推挽。HSE×9后72MHz，APB1分频2，定时器时钟仍72MHz，因此PWM为1kHz。 |
| CCR | `motor_port.c::MotorPort_PWM`：`CCR1=round((ARR+1)*PWM/100)`，100对应CCR1=1000，0对应0。没有软件二次反相。 |
| S8050 | 物理电路反相；最终速度方向采用用户实测确认的“占空比增大，转速降低”，不只根据晶体管推断。100表示最小SV请求，不证明机械停转。 |
| SPEED | PA0/TIM2_CH1上升沿捕获、GPIO输入无内部上下拉；PSC=71，1MHz计数、16位溢出由软件扩展。外部OC接口的电平与上拉仍依靠现有硬件。 |
| PPR | `motor_config.h`默认 `3×MOTOR_POLE_PAIRS=6`，新增允许显式覆盖 `MOTOR_PPR`。公式：`RPM=round(f_Hz×60/PPR)`，频率内部单位0.01Hz。 |
| 测速更新 | `main.c::Speed_Service`每次主循环原子快照；`motor_speed.c`只在新sequence到来时加入5个周期样本平均，RPM_AVG由平均频率换算。不存在固定100ms测速窗口。 |
| 捕获异常 | 相邻时间戳不递增、周期小于100µs、过捕获使数据无效并增加CAP_ERRORS；错误计数为累计值，周期有效性恢复后仍保留历史计数。 |
| 原超时 | SPEED最后有效边沿满1000ms即TIMEOUT；首次边沿仅建立参考，至少两个边沿才能形成周期。无效或错误变化时清空平均滤波。 |
| 原状态机 | DISABLED/READY/RUNNING/STOPPING/BRAKING/FAULT。DEBUG人工EN=1或START在USB稳定500ms后以PWM=100使能；NORMAL仍需硬件确认、独立停转及原启动条件。 |
| 原USB | 接收中断只入1024字节队列；主循环预算128字节解析，支持CR/LF/CRLF与分包合包。命令区分大小写，不接受额外空格；只有旧命令hello支持无结束符。发送采用非阻塞队列，状态通常500ms一次。 |
| 原PID | 基线无PI/PID。本次新增独立模块。 |

CubeMX只读检查工具返回执行错误，未据此认定配置有效；以上依据实际IOC、源码、Keil配置及成功编译交叉核对，没有重新生成工程。

## 3. 结构与修改文件

新增：

- `Core/Inc/motor_pid_config.h`：标定确认位、方向、范围、调度和软件限幅参数。
- `Core/Inc/motor_pid.h`、`Core/Src/motor_pid.c`：PI/PID状态、参数接口、100ms服务及反馈保护。
- `work/motor_tests/test_pid.c`、`work/Run-PidTests.ps1`：主机模拟及真实模块集成测试。
- 本说明文件。

修改：

- `motor_config.h`：允许独立配置PPR，保留原默认值。
- `motor_control.h/.c`：新错误/故障名称，受状态和校准保护的 `Motor_ApplyClosedLoopPWM`；手动PWM在闭环时拒绝；STOP、EN撤销和故障清理PI。
- `main.c`：在测速、原安全服务和命令解析之后调用PI服务；状态缓冲改静态，避免新增栈峰值。
- `motor_protocol.h/.c`：新增命令、严格十进制范围检查、追加状态字段，缓冲容量扩至768字节。
- `usbd_cdc_if.c`：回复缓冲改静态；闭环中若回复背压阻止接收命令，立即触发COMM_OVERFLOW撤销EN，防止STOP无限排队。原手动收发路径保留。
- Keil `.uvprojx`：加入 `motor_pid.c`。
- 原两份测试脚本：链接新增模块；`.gitignore`：排除可重建的模拟CSV。

`motor_port.c/.h`、`motor_speed.c/.h`、`tim.c`、GPIO、IOC、HAL/CMSIS、启动文件和既有方向/刹车实现未改写。没有新增控制引脚或伪造硬件反馈。

## 4. 控制计算与时序

前台路径为：USB接收中断入队 → 主循环测量更新 → 原状态机保护 → 命令解析 → PI服务 → 受保护的PWM接口 → 原MotorPort_PWM → TIM3 CCR1 → PA6 → S8050 → SV。计算不在USB或捕获中断中运行，不使用HAL_Delay。

名义控制周期100ms，前台调度达到周期且有新sequence时计算一次。使用无符号tick差处理HAL计数回绕；积分和斜坡用实际经过时间dt，迟到时不补算多个假周期。无新样本时保持输出和积分。超过300ms未完成有效控制更新，报PID_CYCLE并撤销EN。

目标先从接管时RPM_AVG向用户目标按100RPM/s斜坡移动；该值是保守的软件初值，仍需实物评估。`ERROR_RPM=RAMP_RPM-RPM_AVG`，状态中的误差按整数截断显示，内部使用float。

```text
e = ramp_target - filtered_rpm
I_candidate = clamp(I + Ki*e*dt, -100, +100)
D = 一阶低通后的 d(filtered_rpm)/dt
u_raw = Kp*e + I_candidate - Kd*D
u_limited = clamp(u_raw, 实测PWM范围对应的努力量范围及每秒2百分点变化限制)
I = clamp(I_candidate + u_limited - u_raw, -100, +100)
```

反向配置下努力量 `u=100-PWM`，因此正误差增加u、减小PWM。通过回算限幅后的输出抑制积分饱和，积分自身也有限幅。变化速率采用连续内部输出积累，实际仍沿用整数百分比PWM接口，取最近整数，所以示波器上会看到1个百分点台阶。Kd默认0；启用后微分作用于测量而非目标，以减少目标阶跃冲击，滤波时间常数0.2秒。

## 5. 标定参数与运行范围

| 参数 | 当前值 | 含义 |
| --- | --- | --- |
| MOTOR_PPR | 6 | 指导书值，未独立校准。 |
| MOTOR_PID_PPR_VERIFIED | 0 | 只有完成转速计/脉冲计数校验后才修改。 |
| MOTOR_PID_PWM_VERIFIED | 1 | 用户已确认PWM与转速的方向。 |
| MOTOR_PID_PWM_DIRECTION | -1 | PWM增大，转速降低。 |
| MOTOR_PID_RANGE_VERIFIED | 0 | 尚未建立稳定PWM/RPM工作区间。 |
| MOTOR_PID_PWM_MIN/MAX | 0/0 | 禁止投入的占位值，不代表可运行区间。 |
| MOTOR_PID_RPM_MIN/MAX | 0/0 | 禁止投入的占位值，不假定任何转速范围可达。 |
| Kp/Ki/Kd | 0/0/0 | 每次复位清零；串口参数不写Flash。 |

`MotorPid_Calibrated`同时检查确认位、方向±1、PWM范围0..100内且min<max、RPM范围正数且min<max及软件上限100000，以及最低目标的预计脉冲周期不超过300ms。该软件上限不是可达转速承诺。真实范围必须来自已测稳定工作点，并留出调节余量。频率达到捕获软件边界时还应检查100µs最小周期约束。

初次整定从小负载、较窄的已测范围开始。不要只把确认位改为1：先记录数据、核实比例和方向，再填写实测上下限。正常固件仍保持正式硬件锁，不能为了启动而设置HW_VERIFIED或删除停转条件。

## 6. PPR校准方法

用独立光电转速计测量机械轴RPM，在至少三个稳定工作点同时记录FREQ、RPM、RPM_AVG、SPEED_VALID、CAP_ERRORS。

`PPR_measured = SPEED频率Hz × 60 / 转速计RPM`。

如果安装条件允许，也可在安全断能、可人工转动且驱动器测速接口仍按手册正确工作的条件下，计数若干个已知机械转数对应的SPEED边沿。不能假定失电后的驱动器仍输出测速。

确认没有重复边沿、干扰、超时或计数错误，再把经过多转平均且有依据的PPR写入 `motor_config.h`，并记录测量误差。不要用“RPM刚好接近预期”代替校准；修改PPR后需重新核查工作范围和停止阈值。未校准前串口RPM属于按PPR=6估算的值。

## 7. SSCOM完整指令表

命令区分大小写，使用ASCII，通常以CR、LF或CRLF结束。新增命令也沿用32字节行缓冲与严格语法。

| 命令 | 作用及条件 |
| --- | --- |
| hello | 原通信测试，可省略结束符。 |
| HELP / STATUS | 帮助和当前完整状态。 |
| PWM=0..100 | MANUAL直接调占空比；不使能电机。闭环时返回ERR PID_ACTIVE。原故障/停止状态限制继续有效。 |
| EN=0 | 撤销使能并取消闭环；保留原状态机停止语义。 |
| EN=1 | DEBUG明确人工使能命令，以PWM=100接管；NORMAL仅准备启动，仍受原联锁限制。 |
| START | DEBUG与EN=1相同；NORMAL按原准备状态及启动条件运行。不会自动进入PI。 |
| STOP | 优先取消PI并撤销EN，PWM回原停止值100；不盲目施加刹车，不等于确认物理停转。 |
| FR=0 / FR=1 | 原方向控制，0正向、1反向；保留停止/人工确认要求。 |
| DIR=FWD / DIR=REV | 原方向别名。 |
| BRK=0 / BRK=1 | 释放/施加刹车，保留原停止条件；低电平施加刹车。 |
| CONFIRM_STOP | DEBUG操作者观察实物后声明停转；不设置正式STOP_CONFIRMED或HW_VERIFIED。 |
| CLEAR_FAULT | 原清故障流程；清除后仍不启动、不恢复PI。 |
| PID=0 | 返回MANUAL，清积分/微分，保持当前PWM；不等同STOP。 |
| PID=1 | 请求闭环接管，不使能。需全部标定通过、已经RUNNING、EN请求有效、无故障/刹车、GPIO正常、有效且足够新鲜的SPEED、当前PWM在已测范围、有效目标及Kp/Ki至少一个非零。重复发送不重置正在运行的控制器。 |
| RPM=整数 | 设置已标定范围内目标，不使能、不自动切换闭环；运行中通过斜坡改变目标。范围未标定时拒绝非零目标。 |
| RPM=0 | 清目标；若在闭环则走原STOP。MANUAL下仅清目标，不改变原手动运行状态。 |
| KP=数值 | 0..1，最多3位小数，单位：PWM百分点/RPM；仅MANUAL可改。 |
| KI=数值 | 0..1，最多3位小数，单位：PWM百分点/(RPM·s)；仅MANUAL可改。 |
| KD=数值 | 0..1，最多3位小数，单位：PWM百分点·s/RPM；默认0，仅MANUAL可改。 |

增益范围是输入保护，不是推荐整定值。拒绝负号、正号、科学计数、NaN、Inf、空值、尾随字符或超过三位小数。例如 `KP=0.020`合法，`KP=.02`、`KP=2e-2`、`KP=0.0001`非法。

当前未标定版本可发送 `STATUS`、`KP=0.020`、`KI=0.010`、`KD=0`、`PID=0`验证解析；不会因此启动。`RPM=1500`和`PID=1`应返回CALIBRATION_REQUIRED。

## 8. 状态字段与模式切换

原FREQ/RPM/FREQ_AVG/RPM_AVG/PWM/DIR/BRK/EN/DRIVE_EN/STATE/SPEED_VALID/SPEED_STATUS/FAULT/HW_VERIFIED/STOP_CONFIRMED/CAP_ERRORS/MODE/EN_GPIO/BRK_GPIO/DEBUG_STOP_ACK继续保留。新增：

- `CTRL=MANUAL|PID`；故障或STOP后取消PI。
- `TARGET_RPM`为用户目标；`RAMP_RPM`为内部斜坡目标。
- `ERROR_RPM`为内部斜坡目标减RPM_AVG，而非TARGET_RPM直接相减。
- `KP/KI/KD`实际参数；`PID_CAL`全部标定是否通过。
- `PPR`及`PPR_VERIFIED`明确测速比例状态。
- `PID_STATE=MANUAL/TRACKING/WAIT_SAMPLE/ACTIVE/STOPPED/FEEDBACK_LOST/CYCLE_TIMEOUT/USB_LOST`。

进入PI时从当前PWM与RPM_AVG跟踪，首次计算周期也只跟踪，不立即跳变。PID=0保留最后一次整数PWM，后续由人工PWM命令控制；停止、故障、撤销EN会清理PID状态，不会等待下一控制周期继续输出。方向和刹车继续交给原状态机，PI没有独立改GPIO的路径。

状态发送仍为500ms一次，原电机状态/故障变化可提前报告。USB BUSY时保留发送缓冲，回复与状态分开排队。加长字段会影响按固定列数解析的上位机，应按字段名读取。GPIO字段仍是输出锁存值，不是驱动器物理反馈；ACTIVE也仅表示控制算法正在用有效样本工作，不证明机械速度已校准或成功跟踪。

## 9. 反馈和故障处理

闭环不允许把无效RPM=0当作正常误差。有效位丢失、SPEED状态不是NORMAL、原始或平均RPM为0、捕获错误增加、最后边沿超过300ms：立即撤销EN，FAULT=NO_SPEED，PID_STATE=FEEDBACK_LOST。此门限比原手动测速1000ms超时更严格。没有新sequence时不积分，保持输出，显示WAIT_SAMPLE，最多等待到上述保护触发。

控制服务间隔超过300ms：FAULT=PID_CYCLE。测量超出标定RPM上限：FAULT=PID_RANGE。USB未配置/断连时闭环立即撤销EN并报USB_LOST，独立于手动模式原有1秒宽限设置。接收溢出或闭环回复背压：COMM_OVERFLOW。GPIO等原保护优先，已有故障可能先于PI服务锁存，最终以FAULT字段判断。

所有上述处理均通过原Motor_RaiseFault/DriveOff撤销EN，不自动刹车、不自动重启。反馈恢复或USB重新连接不会恢复PI，必须观察实物并按原清故障流程操作，再显式使能和接管。主循环完全卡死期间软件无法执行撤销EN，最终安全仍需要已验收的硬件/看门狗设计；正式联锁尚未完成。

## 10. Keil编译结果

使用当前工具链和原目标配置，在独立验证副本编译。NORMAL仅增加 `MOTOR_DEBUG_MODE=0`，两个模式均保留PPR未校准、范围未标定、HW_VERIFIED=0。没有替换芯片、编译器、内存布局、启动文件或CubeMX生成代码。

| 模式 | 错误 | 警告 | Code | RO-data | RW-data | ZI-data |
| --- | --- | --- | --- | --- | --- | --- |
| DEBUG | 0 | 0 | 25812 | 1924 | 504 | 11864 |
| NORMAL | 0 | 0 | 25920 | 1844 | 528 | 11864 |

两个模式均链接成功并生成AXF/HEX/MAP/SCT。链接表确认MotorPid_Service、MotorPid_SetMode、MotorPid_SetTarget、Motor_ApplyClosedLoopPWM和PID内部数据已链接；RAM占用低于STM32F103CB的20KiB。新增大缓冲采用静态存储；保留原2KiB栈。实际日志、输出哈希、HEX校验与源码一致性见交付验证记录。编译成功不是电机验收。本次构建产物单独交付，原MDK输出目录内的旧AXF/HEX未覆盖，不应拿旧产物当成本次固件。

## 11. 主机测试及简化模型

`work/Run-PidTests.ps1`先运行原DEBUG、4种NORMAL配置及极对数测试，再编译7种PI测试：交付DEBUG、交付NORMAL、模拟负向PWM DEBUG、模拟NORMAL未解锁、模拟NORMAL已满足测试联锁、PPR仍未确认、模拟正向PWM。

模拟参数仅通过主机编译命令传入，不写入交付固件：负向PWM20..90、RPM100..3000，正向PWM10..80；这些是人工模型范围，均不是实物测量结论。模拟NORMAL里的HW_VERIFIED=1只存在于HAL/GPIO被mock的主机可执行文件。

已通过：误差两方向、PWM上下限、长期饱和及恢复、积分限幅、目标阶跃/斜坡、测速噪声、无新样本冻结、SPEED_TIMEOUT、无效/零RPM、异常计数、STOP、撤销EN、RPM=0、手动/闭环无突跳、PWM争用拒绝、目标越界、严格参数解析、USB丢失及回复背压、接收溢出、GPIO故障、方向/刹车原限制、实际150ms积分dt、tick回绕及非零Kd测量微分。

简化模型为一阶惯性、时间常数0.7秒、每努力量百分点50RPM、负载使速度上限2400RPM，叠加确定性的±6RPM噪声。目标序列2200→不可达3000→1000RPM；3种可运行模拟配置均完成约220秒轨迹并在最后稳定到约1000RPM，2200平台误差小于70RPM，积分与输出限幅断言通过。输出CSV供复核。此模型不包含真实驱动器死区、启动阈值、机械负载、延时及硬件噪声，不能证明实际稳定性，也不能据其增益直接投入实物。

## 12. 实物标定和PI整定顺序

1. 独立确认安全停止、可靠急停/断能方式，核实EN/BRK实际接线。先使用原手动模式，不能因状态显示OFF就假定轴已停。
2. 验证USB、STATUS、PWM命令和示波器上的PA6占空比；核实S8050后SV波形，记录PWM增减的实际速度方向。
3. 在人工监督下从已知最小SV请求端逐步寻找稳定工作点。记录至少三组 `PWM、FREQ、独立转速计RPM、RPM_AVG、CAP_ERRORS`；涵盖拟使用的负载，记录稳定最小/最大值和启动阈值。0和100都不能直接视为安全连续运行点。
4. 按第6节校准PPR，再确定留有余量的PWM和RPM范围，填写配置并保存测量依据；逐项完成PI确认位后重新编译。不得改变正式安全锁来绕过NORMAL限制。
5. 另行授权后烧录，并在MANUAL先运行到已测范围内的稳定点，确认SPEED_VALID=1、CAP_ERRORS不增加、反馈年龄足够新鲜。
6. 保持Kd=0，从较小Kp、Ki=0开始。增益最小分辨率0.001，先从与当前转速接近的小目标变化观察；不照搬模拟的0.020/0.010。存在死区或响应过快时，先缩窄范围/降低目标斜率、PWM变化速率，避免盲目增益加大。
7. 已在安全范围稳定运行、目标与增益设置合法后，人工发送PID=1接管。它不会从静止启动，也不会负责开环启动。观察TARGET/RAMP/ERROR、实际PWM、测速及故障。
8. 若比例控制有稳定静差，PID=0后逐步增加Ki，再重新接管。不要在ACTIVE时直接改增益。每次只调整一个参数，记录超调、稳定时间、负载变化及限幅情况；初期不启用Kd。
9. 出现振荡、反馈异常或超速倾向时STOP并观察实物。测试结束后STOP，确认停转；最后再评估负载阶跃、反馈断线和USB断连处理，相关实物测试需单独授权。

## 13. 尚待人工确认

尚缺独立PPR校准、稳定且有余量的PWM/RPM工作区间、真实负载下的采样噪声及惯性、速度变化延时、启动死区、可靠停转反馈和完整正式安全联锁。当前100ms/300ms、100RPM/s及2PWM百分点/s只是软件初值，必须结合实测重新评估。没有确认ALM接法或将其当作停转信号。

## 14. 恢复原手动控制与Git基线

正常切回手动使用 `PID=0`，保持当前PWM；需要停止使用 `STOP`或`EN=0`。故障时先排查并按原流程清除，再使用PWM，不能用PID=0清除故障。复位默认也是MANUAL、全增益0，不恢复上次PI状态。

源码基于 `feature/pid-speed-control` 的 `915a68c44ee4daa99aeca775d9514af855307470`，原main与 `v0.1.0-hardware-debug` 不移动。此次修改未自动提交或推送。需要回看完整原手动基线时，在新目录使用 `git worktree add --detach ..\STM32_USB_PWM_Test_manual v0.1.0-hardware-debug`，保留当前修改，避免reset/clean覆盖工程。
