# 双电机 Git 修改记录

## 基线与保护

- 原仓库：C:\Users\17156\Desktop\电机调试\sv调试\STM32_USB_PWM_Test。
- GitHub 私有仓库：https://github.com/ohhhal575-glitch/STM32-BLDC-Motor-Control。
- 本次沿用已有 feature/dual-motor-control，未重新建分支。
- 父版本：feature/pid-speed-control，6bd985610e79a6c885aac13f0ffe4fcca451b980。
- main 保留 915a68c44ee4daa99aeca775d9514af855307470。
- 原 v0.1.0-hardware-debug 标签对象保留 eb3fdc7b00b88baf52b202c7b530248dffee01f5，指向 main 基线。
- 不合并 main、不移动旧标签、不强推。

开发前 PID 基线 ZIP、SHA256 清单、中断恢复前开发副本 ZIP 均保存在 Codex 交付目录。原工程历史备份、未跟踪的旧构建输出等保留在原位置，不清理用户文件。

## 本次变更

新增 dual_motor.c/.h、dual_motor_config.h、双机集成测试 C/PowerShell 和五份双电机说明。修改定时器、IRQ、主循环、端口、测速、原状态机保护入口、协议、CDC 队列及 Keil/IOC 引用。原单电机 PI 模块只增加输出管理互斥，原算法继续保留。

中断恢复时桌面仓库干净，双机源码位于已存在的工作副本。恢复工作先做副本备份，再补齐以下缺口：

1. 原 M1 状态机与双机协调器同步运行/停止/故障，防止旧命令或定时任务重新写输出。
2. 双机启动落实 USB、停止、标定、刹车、通道和范围检查；M2 人工调试默认接线锁保持为 0。
3. 两路独立 PI、测速无效/超量程、各自控制周期和共享故障保护。
4. 转速差启动及目标变化宽限、持续时间门限，默认关闭监测。
5. 状态字段唯一化和协议明确化；原单电机 PI 显式使用 RPM1/PID1。
6. 双机测试改为真实控制、端口、USB 和捕获代码的集成测试，取消仅模拟控制器依赖的测试方式。

测试 EXE、模型 CSV、日志、AXF/HEX、备份 ZIP 不提交；保留能重建的 C/H、测试脚本、IOC、uvprojx、启动/依赖和说明文件。

## 使用

```powershell
git status --short --branch
git diff
git log -1 --oneline
git switch feature/pid-speed-control  # 先提交或备份当前修改，才切换
```

本说明随双机开发提交保存，具体 SHA 以该分支 git log 和最终《Git推送核验.json》为准。提交主题为：

`feat: implement dual motor control pending hardware validation`

本提交明确表示待硬件验证。PPR=6 尚未独立校准，PWM/RPM 稳定区间未实测，双机 PID_CAL 和正式硬件锁继续关闭；不表示正式稳定或实物闭环已经验收。
