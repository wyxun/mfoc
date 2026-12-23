# 短脉冲与 Motor 的接入契约

第 2 次合入由 `motor-tuning` 验收 M1～M7，并据本文确认互斥接口。第 4 次合入时，由 `motor-tuning` 作为 `mfoc_motor.c` 唯一修改人，交付 Motor 接入。总控将其与 commissioning 模块、可选静态 Port 绑定及统一 ABI v3 原子集成。ABI v3 要求应用、库、Port 和 ISR 使用同一头文件与配置重建。未绑定静态适配器的目标拒绝有源启动。

## 功率级所有权与起桥

1. Port 按**物理功率级**管理占用。调用方持有算法会话，Port 静态绑定验证功率级、Motor 和会话匹配，并记录预留、活动及退出待见证状态。`mfoc_motor_t` 布局保持不变。多个 Motor 共享功率级时，普通和专用起桥均通过同一处串行仲裁，检查和取得占用是一次操作。诊断预留期间，其他 Motor 即使处于 `IDLE` 也不得开该桥。普通 Start、HFI、OpenLoop、Align、SensorlessStart 和辨识均检查预留后才修改模式。活动期也拒绝该 Motor 的 SetCurrent/SetSpeed 和模型变更。
2. 专用前台入口为 `mfoc_motor_StartCommissioning(motor, pulse)`。从无故障 `IDLE` 开始，排除对齐、开环、辨识及其他激励占用。调用方预留会话后，用关桥见证和 Port 资格调用 `mfoc_comm_PulseBegin()`。专用入口只接受该功率级已预留的同一 Motor 和会话、`COOL` 以及新鲜关桥见证。Port 资格包括有效采样窗、实测装载与写入截止、独立 Break、ADC 失联关门及可见证的门控。
3. 前台在开桥前撤销旧 `gates_closed` 见证，发布完整会话、限值、截止和活动归属，再启用独立监护。复用 `_mfoc_motor_StartPwm()` 的中性装载握手，并由 Port 检查首条用于差分的记录对应完整中性区间。AT32 的 `MFOC_PORT_IRQ_DURING_START=1` 可在 `pwm_start()` 返回前进入首拍。启动返回后保持抢占过程中写入的故障或终态。预约前须确认母线就绪。脉冲 claim 后启动握手失败（含 START_BLOCKED）走 PWM 故障 Trip 和会话中止，禁止以 NO_ABORT 退回 COOL。普通 claim 的 START_BLOCKED 可用 closed(NO_ABORT, OK) 释放归属。
4. ADC IRQ 若在提交非中性值后消失，硬件或独立定时路径须保证非中性激励最多一个生效区间，并按独立截止撤门、锁存失帧原因。历史 200 µs 缺帧探针不能证明 50 µs 单拍上限。板级监护必须早于开桥。

## ISR 仲裁与唯一 PWM 提交

一次采样中断最多调用一次 `mfoc_port_current()`。独立板级故障可在取样前由板级 IRQ 路径关桥。Motor 对已取样帧按以下顺序处理。

1. **板保护或无效采样。** 先消费该功率级已锁存的保护首因，再检查本帧返回值。任一失败就 Trip，当拍不提交 PWM。板级抢占路径可先关硬件并锁存，再由可串行访问会话的一侧收尾。PWM 提交和开桥在板级锁存期间拒绝。
2. **M1 通用软过流。** 运行现有 `_mfoc_motor_CheckOvercurrent()`。编译启用且实例配置了 `i_fault` 时，活动脉冲拍同样参与 M1 连续计数和复位。M1 当拍触发则记录过流首因并立即结束该拍。关闭 M1 或未配置阈值的目标继续运行已有零值行为。
3. **脉冲保护与动作。** 只对当前活动会话传入通过前两层的同一帧。诊断执行独立的单拍 `max(|Iuvw|) >= current_limit` 门槛，即使 M1 尚在去抖也立即 Trip。PulseStep 提供 duty 或关桥动作。Motor 是唯一写方，`WRITE` 经共享 PWM 提交点最多写一次，`CLOSE` 或 `TRIP` 不写 duty。活动期跳过 Clarke、闭环及辨识，常规电压历史和 Core 输出有效位保持起桥清空状态。

### 静态 Port 接口

Motor 在编入标定时包含 `<mfoc_port_comm.h>`。默认适配允许普通控制，专用启动返回失败。项目获得板级资格后，将其适配头目录置于库的 `port/include` 之前，所有相关编译单元使用同一配置。适配器可用直接函数调用绑定，每个物理功率级独立存放预留的 Motor、会话和锁存状态。下列函数共用 `mfoc_port_commissioning_` 前缀。[默认适配](../../port/include/mfoc_port_comm.h) · [外部函数声明](static_port/mfoc_port_comm.h)

| 函数 | 由 Port 承担的操作 |
| --- | --- |
| `guard(m)` | 以请求方为参照返回 FREE、RESERVED（本机诊断预留）、OTHER（其他 Motor 占用）或 LOCKED。普通启动、命令和故障清除按该状态仲裁。 |
| `claim(m,p)` | 在开桥前原子取得占用；普通启动传入空会话。专用启动核对已绑定的同一 Motor、会话、板级资格、本档一次性许可，并重新读回门控。消耗许可后，发布活动会话并撤销旧见证。 |
| `active(m)` | ISR 取得本 Motor 正在执行的会话。另一台 Motor、普通运行及停机后等待收尾时均返回空。 |
| `fault(m)` | 提供该功率级锁存的板级故障首因。独立保护先直接关门，再由串行路径收尾。 |
| `closed(m,reason,stop_rc)` | Motor 请求物理关桥后通知 Port。正常 CLOSE 传 NO_ABORT，主动 Stop 传 CANCELLED。保留板级或脉冲首因，返回停机或读回失败，保持诊断预留到前台收尾。 |

首次许可由板级预留并见证关桥后签发。续档许可只能由 Port 前台重新读回实际门控、成功结算本档并确认 Motor 回到 IDLE 后签发。调用者直接执行 `PulseFinishLevel(true)` 或保留 `pulse.gates_closed` 均不能取得许可。实际硬件按中断优先级序列化仲裁、发布和收尾；测试 Port 用顺序事件驱动并在 `pwm_start` 内注入首拍抢占。

首拍抢占时，Port 以开桥时的区间编号和刚完成区间的中性占空比核对采样来源。陈旧 ADC 触发采样故障，保护路径当拍撤门。独立监护在开桥前启用，持续到真实关桥读回成功；停机命令失败时，即使活动会话已经退出且 ADC 中断消失，硬件截止仍能关桥。功率级持有者停机失败期间，其他 Motor 的 Stop 先按 OTHER 返回，保留双方的门控和软件状态。

Break 首因持续锁存到前台归档。Motor 在 `closed` 返回后再次读 `fault(m)`，捕获关桥期间的 Break。前台在结算前也读锁存，捕获 CLOSE 与归档之间的 Break，两种情形均作废本档。板级实现须将故障读取、许可签发与占用转移按功率级串行化。

公共 Trip 路径也负责将采样、M1、PWM 和外部故障写入所占用的会话。若 PulseStep 已锁存首因，则保留它。PWM 拒写、晚写或跨 UEV 时，当拍以 PWM 故障 Trip 并关闭输出。若先有板级锁存原因则保留该原因。作废整档全部候选样本，禁止继续提交、续跑、升档或向诊断分析交付结果。预装载期间硬件直接关门，排入中性值无法撤回在途中或已装载的脉冲。

## 关桥语义与独立见证

- 内部 `_mfoc_motor_Close()` 与公开 Stop 共享现有关桥和复位路径。正常 CLOSE 保留 `WAIT_CLOSE`，允许前台取得见证后结算。公开 Stop 把仍占用的会话记为取消，覆盖等待见证和前台已完成上一档、但下一档尚未开桥的两个窗口。已有板保护首因时保留原值。外部 Trip 保留 Motor 首因位并结束会话。先撤销 `RUNNING` 并关硬件，再发布退出结果。
- 停机失败或应见证时读回失败，锁住该功率级的重新启动路径，并把 Motor 置为 `FAULT`。在退出路径先归档已知首因，再以 `STOP_FAILED` 调用 `PulseAbort`，令 `stop_failed` 锁存。独立读回更新 `gates_closed`。重复 Stop 可再请求关硬件，普通 Start、专用 Start、升档及 Motor ClearFault 均不能借此解锁。功率级继续拒绝来自同一或其他 Motor 的启动请求。
- 由静态 Port 读取实际门控及适用的外部驱动使能。G431 复读 TIM1 `CCER` 全部三相正互补通道使能位均为零，核对 `BDTR.MOE` 与 Break 锁存。SafeStop 可以保留 MOE，仅凭 `!IsEnabled()` 也可能漏掉部分相仍使能。AT32F413 复读 TMR1 `brk_bit.oen == 0`，核对 `TMR_BRK_FLAG`、物理 Break 和板级保护原因。现有 `pwm_stop()` 返回 OK 本身只是执行关门请求。任一板都用读回见证独立确认相输出失能。
- 在 IRQ 写方退出后，前台把见证传给 `mfoc_comm_PulseFinishLevel()` 并归档。功率级占用保持到有物理关桥见证且前台收尾完成。仅正常档位 `PulseFinishLevel()` 返回 OK、会话处于 `COOL`、Motor 处于 `IDLE` 且原预留仍有效时，才允许这同一会话显式续下一档。故障或取消结束本次会话。独立见证显示关门成立的普通故障，仍需显式清故障并重新取得资格。

## 验收归属

| 时点 | 验收 |
| --- | --- |
| 第 2 次合入 | Motor-tuning 分支运行 M1～M7，并登记上述互斥顺序。此时实际 Motor ISR 尚未接入脉冲。 |
| Commissioning 分支的回放 | `pulse_test.c`、`pulse_plant_test.c` 验证算法和物理模型。`hook_replay_test.c` 用真实 Pulse 和模拟 Motor/Port 回放上述事件顺序、故障语义与 M1 开关。真实 Motor 和静态 Port 的软件联调运行 `tests/commissioning/run_motor_hook.ps1`，覆盖 FLOAT/FIXED、预装载 0/1、M1 开关及默认未绑定目标。 |
| 第 4 次合入 | 用真实 Motor 入口和 fake Port 验证两个 Motor 共用功率级争抢、首拍重入、每拍一次采样和最多一次 PWM、板故障与无效采样优先、M1 去抖连续性和诊断触限、PWM 拒写/跨 UEV 同拍 Trip、首因保留、正常 CLOSE 与两种 Stop 取消窗口、见证/停机失败锁住所有起桥。覆盖 FLOAT/FIXED、预装载 0/1、M1 开关、ABI v3 错配负测及诊断关闭的 ISR 机器码、实例尺寸、静态栈与最终目标 ELF 栈峰对照。 |
| 板级单独放行 | 两板读取实际门控并确认独立 Break、失帧关桥及脉冲完整区间。G431 历史单拍记录供复核。AT32F413 当前缺逐拍 PWM 写入截止验证。 |

既有参考见 [Motor 启动与关桥](../../motor/src/mfoc_motor.c)、[Port 中断及预装载契约](../../docs/port-contract.md) 和 [启动中 IRQ 回放](../motor/motor_start_irq_test.c)。
