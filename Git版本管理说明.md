# Git版本管理说明

## 仓库与基线

- GitHub私有仓库：https://github.com/ohhhal575-glitch/STM32-BLDC-Motor-Control
- 本地工程：原有 `STM32_USB_PWM_Test` 目录。以下命令均在该目录运行。
- `main`：保存稳定、经过审查的版本，本次保存的是硬件调试阶段基线。
- `feature/pid-speed-control`：后续PID闭环调速开发分支；在确认本次main和标签推送成功后创建并切换。创建分支不代表已开发PID。
- `v0.1.0-hardware-debug`：本次DEBUG模式源码快照。用户已验证基础功能，但测速稳定性及安全联锁尚未完成最终验收。

本次版本保存不改变固件控制功能，不编译、烧录或运行固件。`MOTOR_DEBUG_MODE=1`、`MOTOR_HW_VERIFIED=0`保留原值。已有调试记录属于历史证据，不能视为本次重新完成的硬件验收。

## 跟踪范围与备份

保留C/H源码、CubeMX的IOC、Keil的UVPROJX、启动汇编、HAL/CMSIS/USB依赖、RTE与DebugConfig、测试源码及脚本、工程说明。

`.uvoptx`含本机调试器设置，不跟踪。当前Keil使用自动生成的链接布局，没有外部自定义scatter输入；生成的SCT位于输出目录，无需提交。今后若增加自定义链接文件，应显式提交。

`.gitignore`排除旧备份、补丁、构建日志、机器证据JSON、可重新生成的测试文件和二进制。当前输出目录内AXF/HEX是旧构建产物，不能冒充本次DEBUG源码对应的发布固件。忽略文件仍留在本地；Git不是这些文件的备份。

执行Git初始化前已建立独立完整ZIP备份，包含所有原有工程文件，并生成SHA256清单；位置见本次任务交付的 `git_baseline` 目录。保留该备份，避免只依赖Git保存本机调试设置和历史资料。

## 查看修改

```powershell
git status --short --branch
git diff
git diff --cached
git log --oneline --decorate -10
git show --stat v0.1.0-hardware-debug
```

`git diff`查看尚未暂存的修改，`git diff --cached`查看即将提交的修改。检查忽略原因可使用 `git check-ignore -v 文件路径`。

## 提交新版本

先确认当前分支，运行必要验证，再按实际修改逐个暂存文件。以下文件名和提交说明为示例：

```powershell
git status --short --branch
git add Core/Src/motor_control.c
git diff --cached --stat
git diff --cached --check
git diff --cached
git commit -m "feat: add reviewed PID speed control"
```

提交前检查敏感信息及构建垃圾；不要提交令牌、密码、私钥。不要为通过提交而跳过检查。测试或验收尚未完成时，提交说明应如实记录状态。

## 切换分支

```powershell
git status
git switch main
git switch feature/pid-speed-control
```

切换前提交当前有意义的修改，或将修改独立备份；不要使用强制切换。Git提示冲突时先处理，不覆盖未提交工作。`main`上的代码应在审查并验证开发成果后再更新。

## 安全查看或恢复硬件调试基线

最安全的回看方式是在全新的相邻目录检出标签，当前工程与未提交修改均保留：

```powershell
git worktree add --detach ..\STM32_USB_PWM_Test_baseline v0.1.0-hardware-debug
```

目标目录必须不存在；若已有同名目录，选择另一个新目录。在该副本继续修复时，可进入副本执行：

```powershell
git switch -c fix/hardware-debug-baseline
```

恢复的是已跟踪文件，忽略的调试设置、旧日志和构建产物需从完整备份取回。不要使用 `reset --hard`、`clean -fd`、强制checkout或整目录覆盖来恢复。需要撤销后续代码时，先审查提交并通过新的撤销提交保留历史。

## 推送与确认

首次推送PID开发分支：

```powershell
git push -u origin feature/pid-speed-control
```

以后在该分支完成提交后执行 `git push`。经过审查后需要推送main时：

```powershell
git switch main
git push origin main
```

已有基线标签不应移动或覆盖。后续阶段使用新的版本标签，显式推送所需标签，不使用强制推送。

核实远程及本次基线：

```powershell
git remote -v
gh repo view ohhhal575-glitch/STM32-BLDC-Motor-Control --json url,visibility
git rev-parse main
git rev-parse 'v0.1.0-hardware-debug^{commit}'
git ls-remote origin refs/heads/main refs/tags/v0.1.0-hardware-debug 'refs/tags/v0.1.0-hardware-debug^{}'
```

本次首次保存时main与标签解引用后的提交应一致。后续main允许向前演进，基线标签保持不变。带注释标签本身的对象SHA与提交SHA不同，比较时使用解引用后的提交。

## 避免误删与泄露

不删除本地备份、不清理未知文件、不强制推送。私有仓库也不应存放密钥。现有工程说明保留了本机路径及历史调试记录；提交使用现有Git身份。若未来公开仓库，应先检查文档、作者信息和完整历史中的隐私内容。

发现异常时先保存 `git status`、`git diff` 输出并另存当前工程，再决定恢复方案。Git干净工作区仅表示已跟踪内容无待提交差异，不表示所有忽略文件已备份，也不表示固件经过实物验收。
