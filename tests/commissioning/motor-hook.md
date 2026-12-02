# 短脉冲与 Motor 的接入契约

第 2 次合入由 `motor-tuning` 验收 M1～M7，并据本文确认互斥接口。第 4 次合入时，由 `motor-tuning` 作为 `mfoc_motor.c` 唯一修改人，交付 Motor 接入。总控将其与 commissioning 模块、可选静态 Port 绑定及统一 ABI v3 原子集成。ABI v3 要求应用、库、Port 和 ISR 使用同一头文件与配置重建。未绑定静态适配器的目标拒绝有源启动。

## 功率级所有权与起桥

1. Port 按**物理功率级**管理占用。调用方持有算法会话，Port 静态绑定验证功率级、Motor 和会话匹配，并记录预留、活动及退出待见证状态。`mfoc_motor_t` 布局保持不变。多个 Motor 共享功率级时，普通和专用起桥均通过同一处串行仲裁，检查和取得占用是一次操作。诊断预留期间，其他 Motor 即使处于 `IDLE` 也不得开该桥。普通 Start、HFI、OpenLoop、Align、SensorlessStart 和辨识均检查预留后才修改模式。活动期也拒绝该 Motor 的 SetCurrent/SetSpeed 和模型变更。
2. 专用前台入口拟为 `mfoc_motor_StartCommissioning(motor, pulse)`。从无故障 `IDLE` 开始，排除对齐、开环、辨识及其他激励占用。调用方预留会话后，用关桥见证和 Port 资格调用 `mfoc_comm_PulseBegin()`。专用入口只接受该功率级已预留的同一 Motor 和会话、`COOL` 以及新鲜关桥见证。Port 资格包括有效采样窗、实测装载与写入截止、独立 Break、ADC 失联关门及可见证的门控。
3. 前台在开桥前撤销旧 `gates_closed` 见证，发布完整会话、限值、截止和活动归属，再启用独立监护。复用 `_mfoc_motor_StartPwm()` 的中性装载握手，并由 Port 检查首条用于差分的记录对应完整中性区间。AT32 的 `MFOC_PORT_IRQ_DURING_START=1` 可在 `pwm_start()` 返回前进入首拍。启动返回后保持抢占过程中写入的故障或终态。启动握手失败走现有 PWM 故障 Trip。
4. ADC IRQ 若在提交非中性值后消失，硬件或独立定时路径须保证非中性激励最多一个生效区间，并按独立截止撤门、锁存失帧原因。历史 200 µs 缺帧探针不能证明 50 µs 单拍上限。板级监护必须早于开桥。

## ISR 仲裁与唯一 PWM 提交

一次采样中断最多调用一次 `mfoc_port_current()`。独立板级故障可在取样前由板级 IRQ 路径关桥。Motor 对已取样帧按以下顺序处理。

1. **板保护或无效采样。** 先消费该功率级已锁存的保护首因，再检查本帧返回值。任一失败就 Trip，当拍不提交 PWM。板级抢占路径可先关硬件并锁存，再由可串行访问会话的一侧收尾。PWM 提交和开桥在板级锁存期间拒绝。
2. **M1 通用软过流。** 运行现有 `_mfoc_motor_CheckOvercurrent()`。编译启用且实例配置了 `i_fault` 时，活动脉冲拍同样参与 M1 连续计数和复位。M1 当拍触发则记录过流首因并立即结束该拍。关闭 M1 或未配置阈值的目标继续运行已有零值行为。
3. **脉冲保护与动作。** 只对当前活动会话传入通过前两层的同一帧。诊断执行独立的单拍 `max(|Iuvw|) >= current_limit` 门槛，即使 M1 尚在去抖也立即 Trip。PulseStep 提供 duty 或关桥动作。Motor 是唯一写方，`WRITE` 经共享 PWM 提交点最多写一次，`CLOSE` 或 `TRIP` 不写 duty。活动期跳过 Clarke、闭环及辨识，常规电压历史和 Core 输出有效位保持起桥清空状态。

下列两段给出窄接入口。第一段的 `_mfoc_motor_CommitPwm()` 由 Motor 复用现有提交点及错误路径，普通控制也走该提交点。第二段插在现有取样与正常控制之间，注释处保留既有采样及 M1 检查。所有新增分支受 `MFOC_COMMISSIONING_ENABLE` 控制。

```c
#if MFOC_COMMISSIONING_ENABLE
static inline mfoc_result_t _mfoc_motor_CommStep(mfoc_motor_t *motor,
    mfoc_comm_pulse_t *pulse, const mfoc_uvw_t *current)
{
    mfoc_uvw_t duty;
    mfoc_comm_action_t action = mfoc_comm_PulseStep(pulse, current, &duty);
    if (action == MFOC_COMM_CLOSE) { return _mfoc_motor_CommClose(motor); }
    if (action == MFOC_COMM_TRIP) {
        uint32_t fault = pulse->reason == MFOC_COMM_OVERCURRENT ?
            MFOC_MOTOR_FAULT_OVERCURRENT : MFOC_MOTOR_FAULT_EXTERNAL;
        return _mfoc_motor_Fail(motor, fault, MFOC_RESULT_SAFETY);
    }
    return _mfoc_motor_CommitPwm(motor, &duty);
}
#endif
#if MFOC_COMMISSIONING_ENABLE
    mfoc_comm_pulse_t *pulse = mfoc_port_commissioning_active(motor);
    if (pulse && _mfoc_motor_CommBoardFault(motor, pulse, &rc)) { return rc; }
#endif
    /* Check existing sample status, then run M1 on current. */
#if MFOC_COMMISSIONING_ENABLE
    if (pulse) { return _mfoc_motor_CommStep(motor, pulse, &current); }
#endif
```

`_mfoc_motor_CommBoardFault()` 消费已锁存的板保护原因，调用 Trip 后返回实际状态并终止此拍。公共 Trip 路径也负责将采样、M1、PWM 和外部故障写入所占用的会话。若 PulseStep 已锁存首因，则保留它。PWM 拒写、晚写或跨 UEV 时，当拍以 PWM 故障 Trip 并关闭输出。若先有板级锁存原因则保留该原因。作废整档全部候选样本，禁止继续提交、续跑、升档或向诊断分析交付结果。预装载期间硬件直接关门，排入中性值无法撤回在途中或已装载的脉冲。

## 关桥语义与独立见证

- 内部 `_mfoc_motor_CommClose()` 与公开 Stop 共享现有关桥和复位路径。正常 CLOSE 保留 `WAIT_CLOSE`，允许前台取得见证后结算。公开 Stop 把仍占用的会话记为取消，覆盖等待见证和前台已完成上一档、但下一档尚未开桥的两个窗口。已有板保护首因时保留原值。外部 Trip 保留 Motor 首因位并结束会话。先撤销 `RUNNING` 并关硬件，再发布退出结果。
- 停机失败或应见证时读回失败，锁住该功率级的重新启动路径，并把 Motor 置为 `FAULT`。在退出路径先归档已知首因，再以 `STOP_FAILED` 调用 `PulseAbort`，令 `stop_failed` 锁存。独立读回更新 `gates_closed`。重复 Stop 可再请求关硬件，普通 Start、专用 Start、升档及 Motor ClearFault 均不能借此解锁。功率级继续拒绝来自同一或其他 Motor 的启动请求。
- 由静态 Port 读取实际门控及适用的外部驱动使能。G431 复读 TIM1 `CCER` 全部三相正互补通道使能位均为零，核对 `BDTR.MOE` 与 Break 锁存。SafeStop 可以保留 MOE，仅凭 `!IsEnabled()` 也可能漏掉部分相仍使能。AT32F413 复读 TMR1 `brk_bit.oen == 0`，核对 `TMR_BRK_FLAG`、物理 Break 和板级保护原因。现有 `pwm_stop()` 返回 OK 本身只是执行关门请求。任一板都用读回见证独立确认相输出失能。
- 在 IRQ 写方退出后，前台把见证传给 `mfoc_comm_PulseFinishLevel()` 并归档。功率级占用保持到有物理关桥见证且前台收尾完成。仅正常档位 `PulseFinishLevel()` 返回 OK、会话处于 `COOL`、Motor 处于 `IDLE` 且原预留仍有效时，才允许这同一会话显式续下一档。故障或取消结束本次会话。独立见证显示关门成立的普通故障，仍需显式清故障并重新取得资格。

## 验收归属

| 时点 | 验收 |
| --- | --- |
| 第 2 次合入 | Motor-tuning 分支运行 M1～M7，并登记上述互斥顺序。此时实际 Motor ISR 尚未接入脉冲。 |
| Commissioning 分支的回放 | `pulse_test.c`、`pulse_plant_test.c` 验证算法和物理模型。`hook_replay_test.c` 用真实 Pulse 和模拟 Motor/Port 回放上述事件顺序、故障语义与 M1 开关，覆盖 FLOAT/FIXED 和预装载 0/1。 |
| 第 4 次合入 | 用真实 Motor 入口和 fake Port 验证两个 Motor 共用功率级争抢、首拍重入、每拍一次采样和最多一次 PWM、板故障与无效采样优先、M1 去抖连续性和诊断触限、PWM 拒写/跨 UEV 同拍 Trip、首因保留、正常 CLOSE 与两种 Stop 取消窗口、见证/停机失败锁住所有起桥。覆盖 FLOAT/FIXED、预装载 0/1、M1 开关、ABI v3 错配负测及诊断关闭的 ISR 机器码、实例尺寸、静态栈与最终目标 ELF 栈峰对照。 |
| 板级单独放行 | 两板读取实际门控并确认独立 Break、失帧关桥及脉冲完整区间。G431 历史单拍记录供复核。AT32F413 当前缺逐拍 PWM 写入截止验证。 |

既有参考见 [Motor 启动与关桥](../../motor/src/mfoc_motor.c)、[Port 中断及预装载契约](../../docs/port-contract.md) 和 [启动中 IRQ 回放](../motor/motor_start_irq_test.c)。
