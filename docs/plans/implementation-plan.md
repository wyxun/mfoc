# MFOC 演进落地方案与多 Worktree 并行开发任务书（冻结定稿版）

> **文档状态**：冻结定稿版（已吸收 [开工前技术评估](implementation-review.md) 全部结论，准予按 Phase 0 启动）\
> **已拍板口径**：虚拟电机 **档位 B** · 接线/传感器自检 **方案 2A**（短脉冲首轮固定 1 拍）· 凸极处理 **策略 3A**（默认 5% 容差）· 跨电机参数化 **P0+P1 全纳入**（软件过流支持编译裁剪）· AT32F413/5562 Hall **切换至默认静止零速保持**\
> **关联文档**：[开工前技术评估](implementation-review.md) · [PC 虚拟电机规划](host-simulation.md) · [首次接线与标定](motor-commissioning.md) · [编码器调试与标定](encoder-commissioning.md) · [换电机算法适配范围](feedback-portability.md)

---

## 一、总体架构、分工与并行开发流水线

本方案按**“Phase 0 公共契约先行 → 4 个正交 Worktree 并行开发 → 按序验收合入”**组织。创建 4 个工作树前，须确保所有负责人拿到**同一份本冻结任务书**与**同一个已合入 `main` 的 `contract-prep` 契约 SHA**。

```mermaid
flowchart LR
    MAIN["main 基线"] --> P0["Phase 0: contract-prep<br/>总控 D1~D2：布局/宏/ABI v2/FFI/夹具"]
    P0 --> B1["worktree: observer-hardening<br/>D8~D13：O-1~O-7"]
    P0 --> B2["worktree: motor-tuning<br/>D11~D17：M-1~M-7"]
    P0 --> B3["worktree: virtual-motor<br/>D12~D19：V-1~V-6"]
    P0 --> B4["worktree: commissioning<br/>D14~D21：C-1~C-5"]

    B1 -->|"1. 验收合入"| M1["主干集成 1"]
    B2 -->|"2. 验收合入"| M2["主干集成 2"]
    M1 --> M2
    B3 -->|"3. 合入复验 B1+B2"| M3["主干集成 3"]
    M2 --> M3
    B4 -->|"4. 仿真联调+台架放行后合入"| M4["最终验收交付"]
    M3 --> M4
```

### 跨 Worktree 文件所有权与估工矩阵（严禁越界修改）

| 分支 / Worktree 名 | 负责人与估工 | 预计合入窗口 | 独占修改/新增范围 |
| :--- | :--- | :--- | :--- |
| `contract-prep`（Phase 0） | 总控，1～2 人日 | D1～D2 | 公共头文件布局扩展、宏定义、ABI v2 升版、Python EKF FFI 同步、库内位置式测试夹具机械迁移；并统筹宿主联调、三套测试总入口（`run_tests.ps1` / `run_abi_tests.ps1` / `check_standalone.ps1`）、独立包导出与最终合并 |
| `observer-hardening` | 观测器负责人，软件 6～9 人日 + 双板取证 1～2 人日 | D8～D13 | `position/src/*`, `motor/src/mfoc_feedback.c`, `tests/position/*`（以及本分支新增声明/实现与对应 ABI 映射） |
| `motor-tuning` | 电机控制负责人，9～14 人日（含双板复测 1～2 人日） | D11～D17 | **严格独占 `motor/src/mfoc_motor.c`**（含与 `commissioning` 互斥的窄接入口）、`mfoc_openloop.c`, `mfoc_sensorless_start.c`, `control/src/mfoc_pi.c`, `identification/src/*`, `tests/motor/*`, `tests/identification/*`, `tests/control/*` |
| `virtual-motor` | 虚拟电机负责人，8～11 人日 | D12～D19 | `examples/host_sim/sim_pmsm.h/.c`, `examples/host_sim/virtual_motor.c`, `Makefile`, `README.md`, `tests/motor/virtual_motor_regression_test.c`（由总控同步登记 `run_tests.ps1` 与 `check_standalone.ps1`） |
| `commissioning` | 接线标定负责人，软件与仿真联调 7～9 人日（台架另计） | D14～D21 | **全新目录** `commissioning/include/*`, `commissioning/src/*`, `tests/commissioning/*`；仅向电机控制负责人交付窄钩子实现与数据契约，**不并行修改 `mfoc_motor.c` 同函数** |

> 注：D1 指项目负责人放行后的首个工作日。共用台架排期、AT32 补同口径时序基线或硬件安全联锁整改，可按实况顺延对应台架放行节点。

---

## 二、Phase 0：`contract-prep` 前置契约提交规划（先入 `main`）

> **设计原则（结合技术评估修正）**：Phase 0 只做**纯布局冻结、宏定义、ABI 升版、FFI 同步、测试夹具迁移及立即可完备实现的小内联/只读工具**，**严禁交付未实现的“假错误桩”函数**。其余尚未实现的功能函数仅在本文书面冻结签名，由对应分支连同声明、实现、`mfoc_abi.h` 映射与单测一次原子交付。

### Phase 0 精确改动清单

| 文件 | 变更内容（严格保持既有逻辑零行为变化） |
| :--- | :--- |
| [mfoc_config.h](../../mfoc_config.h) | 新增 3 个可覆写宏：<br>1. `#ifndef MFOC_COMMISSIONING_ENABLE` 默认 `0`；<br>2. `#ifndef MFOC_MOTOR_SW_OVERCURRENT_ENABLE` 默认 `0`（极限余量板零指令裁剪）；<br>3. `#ifndef MFOC_OBSERVER_SALIENCY_TOL_DEFAULT` 默认 `0.05f`。 |
| [include/mfoc_abi.h](../../include/mfoc_abi.h) | 1. 公共配置与调用方分配的实例布局变更，ABI 标签从 `mfoc_abi_v1_...` 升级为 **`mfoc_abi_v2_...`**；<br>2. 将 `MFOC_COMMISSIONING_ENABLE` 与 `MFOC_MOTOR_SW_OVERCURRENT_ENABLE` 纳入 `MFOC_ABI_SIGNATURE`；<br>3. 补测“旧头/新库、新头/旧库、开关错配”；<br>4. 约定：Phase 0 之后若某分支被迫再次改动公开结构体布局，须经总控审批并递增 ABI 版本号。 |
| [position/include/mfoc_hall.h](../../position/include/mfoc_hall.h) | `mfoc_hall_cfg_t` 尾部追加零值默认字段：`speed_filter_alpha`、`timeout_policy`（`MFOC_HALL_TIMEOUT_ZERO_SPEED = 0`, `MFOC_HALL_TIMEOUT_FAULT = 1`）。 |
| [position/include/mfoc_encoder.h](../../position/include/mfoc_encoder.h) | 直接完备实现 `static inline mfoc_angle_t mfoc_encoder_CountToBam32(uint32_t count, uint32_t counts_per_rev)`（`counts_per_rev == 0` 返回 `{0}`）。 |
| [position/include/mfoc_smo.h](../../position/include/mfoc_smo.h) | 1. **提前升宽防溢出**：`mfoc_smo_coeff_t.speed_span` 与 `mfoc_smo_t.speed_count` 从 `uint8_t` 升宽为 **`uint16_t`**（同步更新 [mfoc_motor.c](../../motor/src/mfoc_motor.c) 错峰相位读取变量为 `uint16_t`）；<br>2. `mfoc_smo_cfg_t` 尾部追加零值默认字段：`speed_window_us`、`speed_filter_alpha`、`min_bemf`、`saliency_tol`；<br>3. 新增 `#ifndef MFOC_SMO_PARAM_MAX_PU` 默认 `4.0f`。 |
| [position/include/mfoc_flux.h](../../position/include/mfoc_flux.h) & [mfoc_ekf.h](../../position/include/mfoc_ekf.h) | 各自在 `*_cfg_t` 尾部追加零值默认字段：`saliency_tol`。 |
| [position/include/mfoc_hfi.h](../../position/include/mfoc_hfi.h) & [mfoc_feedback.h](../../motor/include/mfoc_feedback.h) | 定义 `mfoc_hfi_cfg_t`（含 `unlock_limit`）与 `#ifndef MFOC_HFI_UNLOCK_CYCLES` 默认 `3U`；在 `#if MFOC_FEEDBACK_ENABLE_HFI` 下向 `mfoc_feedback_cfg_t` 尾部追加 `mfoc_hfi_cfg_t hfi;`（全 0 回退宏默认）。 |
| [motor/include/mfoc_motor.h](../../motor/include/mfoc_motor.h) & [mfoc_sensorless_start_config.h](../../motor/include/mfoc_sensorless_start_config.h) | 1. `mfoc_motor_limits_t` 尾部追加 `i_fault`、`i_fault_samples`；<br>2. `mfoc_motor_cfg_t` 尾部追加 `align_time_ms`、`mfoc_sensorless_start_cfg_t sensorless`；<br>3. 新增 `#ifndef MFOC_RUN_MIN_SPEED_PU`（默认等于 `MFOC_START_MIN_SPEED_PU`）；<br>4. 直接完备实现只读接口 `static inline mfoc_angle_t mfoc_motor_GetOpenLoopAngle(const mfoc_motor_t *motor)`（或极简非空读取实现）。 |
| [tests/position/ekf_reference.py](../../tests/position/ekf_reference.py) & [ekf_reference_binding.c](../../tests/position/ekf_reference_binding.c) | 同步更新 Python `ctypes.Structure`（`Cfg` 等）布局，并由 C 侧导出 `sizeof`/`offsetof` 校验函数，在 Python 运行入口强断言 C 与 Python 尺寸与字段偏移逐字节一致。 |
| 库内位置式测试夹具（如 [flux_algorithm_test.c](../../tests/position/flux_algorithm_test.c) 等） | 机械迁移为 C99 指定成员初始化，保证新增尾字段在 `-Wall -Wextra -Werror` 下零告警通过且保持既有行为不变。 |

### 零值默认覆盖规则与行为迁移说明

- **逐字段零值回退**：`mfoc_hall_cfg_t`、`mfoc_smo_cfg_t`、`mfoc_flux_cfg_t`、`mfoc_ekf_cfg_t`、`mfoc_motor_limits_t`、`mfoc_motor_cfg_t.align_time_ms`、`mfoc_sensorless_start_cfg_t` 均支持**逐字段独立覆盖**（填 0 回退默认值，非 0 生效）。
- **整组零值回退**：`mfoc_feedback_cfg_t.hfi` 支持整组全 0 回退全部 `MFOC_HFI_*` 编译宏默认值，非零字段逐项覆盖。
- **零本身有合法含义的开关**：统一通过枚举显式表达（如 `MFOC_HALL_TIMEOUT_ZERO_SPEED = 0` / `FAULT = 1`），不复用数值字段的 0 表达歧义。
- **3 项有意变更的默认行为（须记入发布迁移说明）**：① Hall 超时默认改为零速保持（不再 Trip）；② HFI `TRACK` 态默认连续 3 个载波周期失锁才锁死失败；③ SMO/Flux/EKF 默认允许 5% 电感容差（`|Ld-Lq|/max(Ld,Lq) <= 0.05`）。

---

## 三、公共工程铁律、反膨胀红线与 20 kHz 实时性底线

### 1. 代码克制与反膨胀硬红线（合入审查一票否决项）

> 当前整个 MFOC 核心库仅 **7,688 行**（`examples/` 451 行），单文件多在 130～200 行。**简洁性、可读性与可维护性与功能同等重要——功能通过但代码过度膨胀或过度抽象的 PR 一律打回瘦身后再合。**

1. **体量预算硬上限（核心库净增，不含 `tests/`）**：
   - `observer-hardening`：净增 `≤ 300` 行；
   - `motor-tuning`：净增 `≤ 400` 行；
   - `examples/host_sim/`（`sim_pmsm.h/.c` + `virtual_motor.c`）：`sim_pmsm` `≤ 250` 行，`virtual_motor.c` `≤ 350` 行，保持初学者 10 分钟可通读；复杂边界矩阵断言全放 `tests/`；
   - `commissioning/`（完全独立的可选目录）：总计 `≤ 900` 行，采用 **O(1) 固定小结构体流式统计**（严禁内置大采样缓存数组），**严禁引入 `stdio.h` / 字符串格式化 C 代码打印器**（库只输出结构化结果，打印交由宿主或 PC 示例自行实现）。
2. **禁止过度抽象与配置膨胀**：
   - 严守 MFOC 原有值语义与静态绑定风格——**禁止引入虚函数表/ops 回调指针、`malloc` 动态内存、通用事件总线或“为未来预留”的无用字段**。
   - 辨识去魔数只抽取真正随电机变化的物理关键参数（控制在必要集内），不把内部实现细节泛滥成数十个难懂的宏。
3. **严控 `#if` 污染与函数长度**：
   - 本轮严格锁定只新增 2 个裁剪宏（`MFOC_MOTOR_SW_OVERCURRENT_ENABLE`、`MFOC_COMMISSIONING_ENABLE`），不再私增第 3 个。
   - 新增条件编译逻辑统一封装成短小 `static inline` 辅助函数（关闭宏时为空内联），**保持 `mfoc_motor_Step()` 主流程一目了然，严禁在热路径主干堆砌多层 `#if` 块**；单个函数原则 `≤ 50` 行。
4. **总控合入必查项**：除功能日志外，每个分支提合并时须同步审阅 `git diff --stat` 行数增量、函数体量与头文件整洁度。

### 2. 数值对等与 20 kHz 实时性底线

1. **双数值后端对等**：除 EKF（仅 FLOAT）外，所有模块与新增单测必须在 `FLOAT` 和 `FIXED` 下以 `-std=c11 -O2 -Wall -Wextra -Werror -ffp-contract=off` 全部通过。
2. **ISR 热路径零退化 & 目标固件实测放行**：
   - 所有新增校验、除法、系数换算全部留在 `Init` 或前台 `Run`，`Step` 中严禁引入运行时变量除法或浮点库调用。
   - **G431（170 MHz）硬门禁**：历史上 FIXED SMO 写入最慢 6399 tick（门禁 ≤ 6705，余 306 tick），带退出见证实际退出最坏 8397 tick（保守退出线严格 `< 8436`，**仅余 39 tick / 0.23 µs**）。因此任何改动涉及控制 ISR 时，必须用链接后的目标固件做单变量对照及重拍实测，确保写入 ≤ 80% 截止窗且实际退出严格低于保守线。
   - **AT32F413（200 MHz）基线先行**：改动上板验收前，必须先用当前基线补测同口径的帧就绪、PWM 装载窗和最坏退出上界，再对比改后数据。
3. **可选功能零开销裁剪**：`MFOC_COMMISSIONING_ENABLE=0` 与 `MFOC_MOTOR_SW_OVERCURRENT_ENABLE=0` 时，对应代码必须从控制 ISR 彻底裁剪，不留运行时空分支开销。

---

## 四、4 个 Worktree 详细实施与问题导向验收清单

### Worktree 1：`observer-hardening`（反馈与观测器稳健性加固）

#### 实施要点

1. **Hall 静止零速保持 + 一阶速度滤波**（[mfoc_hall.c](../../position/src/mfoc_hall.c)）
   - `MFOC_HALL_TIMEOUT_ZERO_SPEED`（默认 0，**AT32F413 + 5562 生产工程已确认直接切换**）：超时返回 `MFOC_RESULT_OK`、`*speed = MFOC_ZERO`，角度钳位在当前扇区有效位置停止外推；`FAULT`（1）保留原超时返回 `SAFETY`。
   - **安全底线不变**：非法码（`000 / 111 / >6`）、非相邻跨扇区跳变或同 tick 跳变一律返回 `MFOC_RESULT_SAFETY`。明确冻结超时后的重锚边界：同 tick 异码一律报 `SAFETY`；超时后的非相邻跳码在 O-1 中明确断言（默认走 `SAFETY` 退回重采，杜绝长间隔跳过合法性检查），并单独注明若需检出合法码卡死须靠独立健康信号或项目级运动判据。
   - `speed_filter_alpha` 为 0 按 `MFOC_ONE`（无滤波）；`(0, 1]` 在 `OnEdge` 中对测速做一阶低通滤波，换向或超时重锚定时清零历史。O-2 验收须冻结真实边沿与校准表偏差及测速窗（精确非等宽表在匀速下本身会补偿扇区宽差）。
   - 宿主侧同步更新：5562 切换默认后，旧宿主 2 个期望超时报 `SAFETY` 的单测同步更新，并保留非法码/队列溢出/原始过流/Break 独立负测。
2. **Encoder 非 2 的幂次 PPR 换算**（[mfoc_encoder.h](../../position/include/mfoc_encoder.h)）
   - 补齐 `mfoc_encoder_CountToBam32` 对 1000 / 2500 / 4096 PPR、大计数值回绕与零分母的边界单测。
3. **SMO 可变 `uint16_t` 测速窗、滤波、最小反电势与增益放宽**（[mfoc_smo.c](../../position/src/mfoc_smo.c)）
   - `speed_window_us`（默认 `1000`，范围 `[100, 50000]` us）采用 `uint16_t speed_span / speed_count`（窗长换算用 64 位中间值，覆盖 1 MHz 下 50 ms = 50000 拍）；`speed_filter_alpha` 平滑窗更新后的 `held_speed`。
   - `min_bemf > 0` 时要求 `out->bemf >= min_bemf && held_speed != 0` 才置 `valid = true`。
   - `h / boundary / i_limit` 上限放宽至 `MFOC_SMO_PARAM_MAX_PU`（默认 `4.0f`），并校验 FIXED 中间量不溢出。
   - **错峰重拍覆盖**：原有 `MFOC_SMO_STAGGER_SPEED_PI` 仅在 `speed_span == speed_divider` 时生效，须额外验证测速窗与速度分频不相等及相位 `> 255` 时的重拍行为。
4. **策略 3A：SMO / Flux / EKF 5% 电感容差**（[mfoc_smo.c](../../position/src/mfoc_smo.c)、[mfoc_flux.c](../../position/src/mfoc_flux.c)、[mfoc_ekf.c](../../position/src/mfoc_ekf.c)）
   - 统一容差定义：`|ld - lq| <= tol * max(ld, lq)`（`tol == 0` 取 `MFOC_OBSERVER_SALIENCY_TOL_DEFAULT = 0.05f`）；容差内等效电感 `ls = (ld + lq) / 2`（防相加溢出）**仅用于观测器内部系数**，`ApplyModel` 保留 `motor->params` 中的原始 `ld / lq`，任一启用观测器拒绝时整笔回滚。
   - 确认纯 `POSITION`（无感观测器均未编译）构建接受任意合法凸极 `ld != lq`。
5. **Flux FIXED 分字段定标与状态防截断加固**（[mfoc_flux.c](../../position/src/mfoc_flux.c)）
   - **分字段定标（严防溢出与截断）**：
     - 小磁链会放大 `pll_kp = cfg.pll_kp / flux`（远超 Q30 的 `[-2, 2)`），大增益字段必须保留足够整数位宽（如 Q15）；现有磁链上限 `16 PU` 的平方已达 `256`（超出 32 位 Q24 上界 128），`flux_sq` 与双轴平方和必须使用 `int64_t` Q30 并证明后续乘增益的范围与饱和顺序。
     - 小系数（`dt / rs_dt / gain_dt / pll_ki_ts`）采用高小数位定标；**`psi_s` 状态须保留亚 Q15 精度/余数累加**，确保每拍微小伏秒能真实累入状态，避免回写 Q15 时全数丢失。
   - 性能口径：`< 30 周期` 作为优化参考目标，最终以两板相同构建/输入的 DWT 增量、末次 CCR 写入、完整 IRQ 退出及反汇编核查（无新增变量除法/软浮点）为准。
6. **HFI 结构体化与统一坏组去抖**（[mfoc_hfi.c](../../position/src/mfoc_hfi.c)、[mfoc_feedback.c](../../motor/src/mfoc_feedback.c)）
   - 原子交付 `mfoc_hfi_InitWithConfig()` 声明、实现与 ABI 映射（保留 `mfoc_hfi_Init()` 兼容宏默认）；**缺历史（`u_previous == NULL`）、缺样或重启复位时严禁清除 `InitWithConfig` 存入的实例配置**。
   - **统一坏组口径（坏轴与相位残差超阈统一管理）**：`MFOC_HFI_TRACK` 已锁定时，前 2 个连续坏组保持 `TRACK` 且**保持 `valid = true`（不清除锁定态退回获取）**、沿用预测角速；出现好组立即清零坏组计数；连续第 3 个坏组（默认 3 个八拍载波周期 = 24 采样拍）锁存 `MFOC_HFI_FAILED`。过流、无效 ADC 帧等继续走独立瞬时保护。

#### 问题导向验收清单（`observer-hardening`）

| 编号 | 验收问题 | 量化通过标准 |
| :--- | :--- | :--- |
| O-1 | Hall 静止 5 s → 低速启动 → 换向 → 堵转，及超时后异常边沿，是否安全可控？ | 默认模式静止超时返回 `OK`、`speed == 0`、角度不越界；**覆盖超时后的非相邻跳码与同 tick 异码**；**补测“有速度指令但无边沿（堵转）”验证电流受 `i_max` 限幅及受控退出**；`FAULT` 模式仍报 `SAFETY`；`000/111` 两种模式均立即报 `SAFETY`。 |
| O-2 | Hall 扇区含 ±5° 机械误差时，速度滤波是否有效？ | 冻结真实边沿与校准表偏差及测速窗，开启 `alpha = 0.25` 速度脉动峰峰值较无滤波降低 ≥ 50%，换向无拖尾。 |
| O-3 | 策略 3A 容差边界及极端输入是否严密？ | 4% 差异通过 `Init`/`ApplyModel`（`ApplyModel` 保留原始 `ld/lq`，任一观测器拒绝整笔回滚）；30% 凸极拒绝；覆盖**恰好 5% 边界、超 1 个量化单位、NaN、非正输入及 `(Ld+Lq)/2` 极限防溢出**。 |
| O-4 | 低磁链高频（`flux_pu = 0.005, fs = 40 kHz, fbase = 100 Hz`）在 FIXED Flux 下是否精准收敛？ | FLOAT/FIXED 均初始化成功，验证每拍小伏秒真实累入状态与 16 PU 平方防溢出，两后端稳态电角差 `< 1°`；目标板实测单变量及重拍时序达标。 |
| O-5 | SMO 50 ms 大窗（1000 拍）、最小反电势与非等分频重拍是否正常？ | 静止 ±0.002 PU 噪声配 `min_bemf` 时 `valid == false`；50 ms 窗宽无溢出；`speed_span != speed_divider` 及相位 `> 255` 组合重拍验证通过。 |
| O-6 | HFI 跟踪态下统一坏组去抖与配置跨复位保留？ | 坏轴与相位残差超阈统一计坏组：前 2 坏组保持 `TRACK` 且 `valid == true` 沿用预测，好组清零，连续第 3 坏组（24 拍）锁存 `MFOC_HFI_FAILED`；缺历史/重启复位不丢实例配置；双后端 + 预装载 0/1 专项回放通过。 |
| O-7 | 全量回归 | `run_hall_tests.ps1`, `run_encoder_tests.ps1`, `run_smo_tests.ps1`, `run_flux_tests.ps1`, `run_ekf_tests.ps1`（含 Python FFI 尺寸偏移校验）, `run_hfi_tests.ps1` 全绿。 |

---

### Worktree 2：`motor-tuning`（Motor 保护、启动接管、开环与辨识参数化）

#### 实施要点

1. **可编译裁剪的软件相电流过流保护**（[mfoc_motor.c](../../motor/src/mfoc_motor.c)）
   - 受 `#if MFOC_MOTOR_SW_OVERCURRENT_ENABLE`（默认 `0`）包裹：关闭时控制 ISR **零指令增量**（保护 G431 FIXED SMO 39 tick 退出余量）；开启时每实例通过 `limits.i_fault`（0 禁用，非 0 须 `>= i_max`）与 `limits.i_fault_samples`（0 = 1 拍即跳）独立配置。
   - 检查 `max(|qU|, |qV|, |qW|) > i_fault`（3 次绝对值比较，零乘除），达连续拍数立刻 `_mfoc_motor_Fail(motor, MFOC_MOTOR_FAULT_OVERCURRENT, MFOC_RESULT_SAFETY)`。
   - **计数器清零契约**：任意正常有效帧（未超限）、`Stop`、`Trip`、`ClearFault`、重新 `Start` 均立即清零连续超限计数，杜绝跨运行残留误跳。
2. **对齐时间、无感启动接管结构体化与最低速解耦**（[mfoc_motor.c](../../motor/src/mfoc_motor.c)、[mfoc_sensorless_start.c](../../motor/src/mfoc_sensorless_start.c)）
   - `align_time_ms` 为 0 回退 `MFOC_MOTOR_ALIGN_TIME_MS`；`mfoc_sensorless_start_cfg_t` 逐字段 0 回退 `MFOC_START_*` 宏。
   - 拆分 `handover_min_speed_pu`（接管最低速）与 `run_min_speed_pu`（闭环运行期 `SetSpeed` 最低速，须 `0 < run_min_speed_pu <= handover_min_speed_pu`）。
   - `blend_turns_per_sec` 改为 `mfoc_scalar_t`（支持 `< 1.0` 圈/秒融合，校验折算步长 `>= 1` BAM32 防止死循环）。
3. **Motor 与 `commissioning` 互斥窄接入口（单线独占 `mfoc_motor.c`）**
   - 由电机控制负责人在 `mfoc_motor.c` 中预留与 `identification` / 常规控制互斥的窄接入口（受 `#if MFOC_COMMISSIONING_ENABLE` 包裹），消费接线负责人交付的窄钩子实现与数据契约。
4. **OpenLoop 极慢加速度余数累加**（[mfoc_openloop.c](../../motor/src/mfoc_openloop.c)）
   - 使用高精余数累加器推进斜坡，消除大惯量极慢加速度（`0.005 PU/s @ 40 kHz`）下整数截断成 0 报错或斜率失真。
5. **低内阻电机边界放宽**（[mfoc_motor_config_internal.h](../../motor/include/mfoc_motor_config_internal.h)）
   - `MFOC_MOTOR_RS_MIN_PU` 默认从 `0.05f` 降至 `0.005f`（保留 `#ifndef` 可覆写）。
6. **参数辨识去魔数 + 失败原因诊断**（[mfoc_identification_algorithms.h](../../identification/include/mfoc_identification_algorithms.h)、[mfoc_identification_rotation.c](../../identification/src/mfoc_identification_rotation.c)、[mfoc_identification_inertia.c](../../identification/src/mfoc_identification_inertia.c)）
   - 全部硬编码魔数提取为 `#ifndef` 可覆写宏（默认值向后兼容），解除惯量激励上限 `0.006f` 硬卡死；原子交付 `mfoc_identification_GetFailReason()` 及对应 ABI 映射。
7. **离线电流环 PI 初始整定辅助**（[mfoc_pi.h](../../control/include/mfoc_pi.h)、[mfoc_pi.c](../../control/src/mfoc_pi.c)）
   - 原子交付 `mfoc_pi_SuggestCurrentGains(...)` 声明、实现与 ABI 映射（校验带宽 `<= sample_hz / 10`），不进入 ISR。

#### 问题导向验收清单（`motor-tuning`）

| 编号 | 验收问题 | 量化通过标准 |
| :--- | :--- | :--- |
| M-1 | 软件过流裁剪、连续滤波、计数清零及 G431 实时性是否全部达标？ | 宏关闭时控制 ISR 零指令增量；宏开启时验证单拍/连续 N 拍跳闸、正常帧/Stop/Trip/Start 清零计数、**触发拍不提交新 duty、关桥失败仍保留诊断**（AT32 须绕开先行的板级原始护栏独立注入）；实测 G431 正常拍及故障拍最坏退出严守 `< 8436 tick`。 |
| M-2 | 能否“0.30 PU 可靠接管，接管后降到 0.10 PU 稳态运行”且支持 `0.25` 圈/秒融合？ | 用独立电机模型验证 `SensorlessStart(0.30f)` 接管后 `SetSpeed(0.10f)` 持续跟踪，并覆盖反馈丢失与超时；`blend_turns_per_sec = 0.25f` 平滑收敛。 |
| M-3 | 不同实例配不同 `align_time_ms`（如 200 ms vs 2500 ms）是否互不干扰？ | 按实例到期后的首次前台 `Run` 精确释放（验收计入前台调度延迟），0 回退 1500 ms。 |
| M-4 | 大惯量极慢加速度（`0.005 PU/s @ 40 kHz, fbase = 50 Hz`，约 `0.671 BAM32/拍²`）是否准确？ | FLOAT/FIXED 均返回 `OK`，覆盖正反向、目标钳位与进入接管，1 s 后速度误差 `< 1%`，ISR 内无新增变量除法。 |
| M-5 | 低内阻电机（`Rs = 0.02 PU`）能否畅通通过 `ApplyModel` 与辨识？ | 全流程回归通过（**允许使用经验证的低电压辨识激励配置**，避免默认激励在低阻电机对齐拍即触限流）。 |
| M-6 | 辨识失败原因码是否准确？调大惯量激励上限宏后带摩擦电机能否测出惯量？ | 锁存首个失败阶段与原因（含 M-1 软过流抢先关桥）；明确 `PRELOAD=1`（ISR 当拍关桥）与 `PRELOAD=0`（中性 PWM 待前台关桥）两条退出上界；带库仑摩擦仿真电机调宏后完成惯量辨识。 |
| M-7 | `mfoc_pi_SuggestCurrentGains()` 给两组参数差 10 倍的电机算出的 PI 是否稳定？ | 公式 $K_p = L_{pu} \cdot bw_{hz} / f_{base\_hz}$、$K_i T_s = R_{pu} \cdot 2\pi \cdot bw_{hz} / f_{s\_hz}$；覆盖 Q15 量化归零边界报错，两组参数在 FLOAT/FIXED 含实际 preload 延迟的 RL 阶跃回归中超调 `< 10%`。 |

---

### Worktree 3：`virtual-motor`（PC 虚拟电机与双电机回归平台 · 档位 B）

#### 实施要点

1. **轻量物理与传感器仿真内核**（`examples/host_sim/sim_pmsm.h/.c`，约 220 行纯 C11）
   - **dq 旋转坐标系 4～8 子步 RK4 积分器**：支持 `Rs, Ld, Lq, flux, pole_pairs, inertia, damping, coulomb_friction, load_torque`。
   - **时序与故障建模**：显式支持 `MFOC_PWM_PRELOAD_DELAY = 0/1` 一拍装载队列、动态母线波动、电流噪声与故障注入（采样失败、PWM 失败、过流尖峰、外部 Trip）。
   - **虚拟传感器发生器**：由独立物理真角驱动，生成虚拟 Encoder（可配原始计数、CPR/PPR、Z 索引、反装、零偏、丢帧）和虚拟 Hall（可配不等宽 6 扇区、120°/60° 布置、漏边沿、非法码）。
2. **分场景教学入口**（重构 [examples/host_sim/virtual_motor.c](../../examples/host_sim/virtual_motor.c)、[Makefile](../../examples/host_sim/Makefile)、[README.md](../../examples/host_sim/README.md)）
   - 保留 `make virtual NUMERIC=FLOAT|FIXED` 一键入口，通过 `SCENARIO=current|speed|hall|encoder|sensorless|fault|dual` 与 `CSV=` 切换场景：
     - `speed` 场景中的**运行期直接反转按有感（POSITION/Hall/Encoder）契约**执行（无感现有 API 运行期拒绝直接过零反向命令）；过零段误差统一使用**绝对误差或以额定量作分母**。
     - `sensorless`（`SMO / FLUX / EKF`）用独立物理真角和实际施加电压评分，观测器严禁读取真角。
     - `dual` 为同一套源码顺序切换两台差异显著的电机配置（24V/4 极对高速小惯量 vs 48V/7 极对低速大惯量高阻）。
3. **回归沉淀与导出同步**：新增 `tests/motor/virtual_motor_regression_test.c`（通过 host Makefile 链接真实 Feedback 与虚拟 Port，区别于默认链接 fake 的 `run_core_tests.ps1`）；**Make 产物键 `PROFILE` 须纳入 `PRELOAD` 延迟标记**，确保 `0 → 1 → 0` 无需清理无缝切换；由总控同步把 `sim_pmsm.h/.c` 等新增源文件纳入 [check_standalone.ps1](../../tests/scripts/check_standalone.ps1) 的显式文件复制白名单。

#### 问题导向验收清单（`virtual-motor`）

| 编号 | 验收问题 | 量化通过标准 |
| :--- | :--- | :--- |
| V-1 | 物理模型本体对低电感电机（$\tau = 100\ \mu\text{s}$）与凸极项是否可信？ | 锁轴分别验 d/q RL 解析解误差 `< 0.5%`；4/8 子步非零末速偏差 `< 0.1%`；另验 $L_d \ne L_q$ 交叉项与正反向转矩；校零严禁篡改物理真角。 |
| V-2 | 电流环、有感速度环运行反转与虚拟传感器是否达标？ | 非零目标电流末窗误差 `< 2%`，零 `Id` 单设绝对 PU 误差带；速度进入并保持 2% 带；超载贴限、卸载恢复；Hall/Encoder 走真实组件覆盖正反转/跨零/漏边沿/掉帧（60° Hall 留原码供诊断、闭环前归一化）。 |
| V-3 | `SMO / Flux / FLOAT EKF` 在 `PRELOAD_DELAY=0/1` 下能否完成无感接管及区间对齐验证？ | 恒母线单拍脉冲独立验首次电流响应分别落在 `k+1` / `k+2`，拒写与重启不带旧 duty；动态母线分记区间真压与提交快照；3 种无感后端均以独立真角评分（候选门槛：末窗电角 RMS `≤ 5°`、峰值 `≤ 10°`，首轮回放确认后冻结）并验失观失败行为。 |
| V-4 | 相同物理参数下 `FLOAT` 与 `FIXED` 是否一致？ | 除 EKF 外双后端独立通过物理门槛（候选门槛：双后端末速差 `≤ 1%` 目标、角误差 RMS 差 `≤ 2°`，首轮回放确认后冻结）。 |
| V-5 | 同源码顺序切换两台差异显著电机配置，是否全部闭环且无状态残留？ | 按 **`A → B → A`** 顺序跑 24 V/4 极对与 48 V/7 极对电机，两台均跑完整无感矩阵并检验无残留状态。 |
| V-6 | 独立源码包脱离仓库构建运行及延迟无缝切换是否通过？ | `check_standalone.ps1` 带齐 `sim_pmsm.h/.c` 全量通过，仓外验证 `PRELOAD 0 → 1 → 0` 无需清理无缝切换。 |

---

### Worktree 4：`commissioning`（陌生电机快速接线、霍尔与编码器自检标定 · 方案 2A）

#### 核心原理与台架安全约束（融合技术评估实测纠偏）

1. **短脉冲查 U/V/W 线序与电流采样极性（首轮固定 1 拍 = 50 µs）**
   - **幅值与脉宽定义**：幅值 $m = |U_{\alpha\beta}| / V_{dc}$（以居中 SVPWM U+ 为例，三臂占空比为 `(0.5+0.75m, 0.5-0.75m, 0.5-0.75m)`），脉宽按**实际生效的 PWM 区间数**计。
   - **安全策略**：由调用方传入安全预算（起始/最高幅值、单拍固定脉宽、冷却等待至实测相电流回落、最小分辨增量与**明确口径的软件硬停止电流上限**，冻结 `max(|Iuvw|) >= current_limit_pu` 当拍关门）。**首轮固定 1 个生效区间（`pulse_samples = 1`，20 kHz 下 50 µs），配正负脉冲与中性对照；仅当前档正常完成、冷却后仍低于辨识门槛才允许升档；幅值升至预算上限仍不可分辨直接返回 `MFOC_COMM_INSUFFICIENT`，绝不自动延长脉宽到 4～8 拍**。
   - **已知两台架首轮参考（须由项目显式选配，不写死进库默认）**：
     - **G431 + 2804（12 V，0.5 A 限流）**：1 拍 50 µs，幅值阶梯 `0.02 → 0.04 → 0.06`（已有单拍实测证据：±0.06 档 k+2 响应 `30.8 ± 3.5 mA` / `8.81 ± 1.01 mPU`，峰流约 `0.125 A`）。
     - **AT32F413 + 5562（24 V，2 A 限流）**：1 拍 50 µs 仿真候选量级 `0.005 → 0.010`（仅有稳态 Rs 均值 42/77 mA，**尚无单拍响应与可信 Ld/Lq，且当前 Port 缺逐拍写入截止检查，尚无已验证的非零单拍开桥档位**，上板前须先补齐时序与安全保护实测）。
   - **硬件保护底线**：Step 读取一次相电流后由短脉冲独占当拍 PWM；程序写中性占空比无法撤回已在途的预装载脉冲，触发软件过流、晚写或采样失联时必须直接关闭相输出，ADC IRQ 消失时由独立限时路径关桥，并与板级硬件 Break 独立分层。
2. **有源低 `Id` 双向慢速扫场标定 Encoder 与 Hall**
   - 直接复用 `mfoc_motor_OpenLoopStart`（闭环电流限流保护）与 `mfoc_motor_GetOpenLoopAngle`。
   - **正反扫场分段契约**：每向从 `IDLE` 启动、`Run` 释放对齐，正反扫场之间**显式停机、确认关桥、分段重建参考**；剔除对齐、缓坡、失步与陈旧帧；**扫场遭遇失步时降级为 `MFOC_COMM_CANDIDATE`**，不把双向平均当绝对精度保证。

#### 实施要点（全新目录 `commissioning/`）

1. **Layer 1：纯数据诊断核**（零硬件依赖，关桥手转 / 端电压 / 有源数据全通用）
   - 统一 4 态结论枚举：`MFOC_COMM_VERIFIED / CANDIDATE / INSUFFICIENT / NOT_APPLICABLE`（附独立中止原因与关门见证）。
   - `mfoc_comm_CurrentCheck*`：支持 `THREE_SHUNT / TWO_SHUNT_UV / UW / VW / SINGLE_SHUNT`；输出 `channel_map[3]`、`sign[3]`、`open_phase_mask` 与歧义说明（两电阻仅核对独立两相；无独立证据时的对称交换等价类诚实输出 `CANDIDATE`）。
   - `mfoc_comm_Encoder*`：**保留原始可观测性**——输入结构同时支持**已折算机械角与原始计数器值、独立机械一圈/Z 索引标记**（使接口能反查 CPR 与四倍频倍率错误）；无独立电角参考时强制将 `pole_pairs` 与 `electrical_zero` 标为 `INSUFFICIENT`。
   - `mfoc_comm_Hall*`：归纳 6 码循环序，反向边沿归入“离开扇区的正向入口”，统计缺码/跳码/非法码；检测到稳定 `000/111` 且构成 6 步格雷码时提示 `suspected_60deg_hall` 与建议 XOR 掩码（缺失码互补时注明存在**两组互补 XOR 解**，且 AT32 启动 Seed 与原码保护须统一归一化后才能有源复验）；有电角参考时产出双向中值 `sectors[6]` 及离散度。
2. **Layer 2：有源安全编排层**（受 `MFOC_COMMISSIONING_ENABLE` 控制，默认 `0` 零开销）
   - 向 `motor-tuning` 负责人提供窄短脉冲钩子实现与数据契约（由其通过独立 `static inline` 封装合入 `mfoc_motor.c` 的互斥接入口）；前台扫场编排器纯状态机调用 `OpenLoopStart / Stop`。
   - 库内**零 `stdio.h`/字符串格式化代码**，只输出干净的结构体结论，日志或配置代码打印由宿主命令或 PC 示例按需格式化。

#### 问题导向验收清单（`commissioning`）

| 编号 | 验收问题 | 量化通过标准 |
| :--- | :--- | :--- |
| C-1 | 在虚拟电机上注入“具有独立证据的”相通道对换、极性反相与单相开路，以及两电阻/等价类场景，诊断是否诚实准确？ | 可辨识故障 100% 精准定位 `channel_map / sign / open_phase_mask`；物理不可区分的等价交换与两电阻重建相诚实输出 `CANDIDATE` 与歧义说明，不误报 `VERIFIED`。 |
| C-2 | 单拍 50 µs 预算试探与过流关桥是否安全可靠？ | 首轮固定 1 拍，档间确认相电流回落，达上限仍不可分辨返回 `INSUFFICIENT` 且不延长脉宽；触及硬电流上限或采样失效当拍直接关桥并报中止原因。 |
| C-3 | 编码器反装 + 随机零偏 + 错填 CPR/极对数 + 静摩擦，能否准确检出并标定？ | 原始计数模式可检出 CPR/×4 错配；双向分段扫场还原 `inverted / pole_pairs / electrical_zero`（无失步时零位误差 `< 2°`，注入失步时正确降级 `CANDIDATE`）；无电角参考拒绝确认电零位。 |
| C-4 | 任意乱序 120° 霍尔与 60° 霍尔（含 `000/111`）能否给出可用表或修正指引？ | 120° 乱序输出表通过 `mfoc_hall_Init()` 并在虚拟电机闭环跑通；60° 霍尔准确提示 `suspected_60deg_hall` 与 `suggested_xor_mask` 并标注复验前提。 |
| C-5 | `MFOC_COMMISSIONING_ENABLE=0` 是否对发布固件零代价？ | 基于**同一版已合入 O+M 的基线**对比 `commissioning` 接入前后且关闭开关的两个构建，ISR 机器码与 `mfoc_motor_t` 尺寸增量为 `0`（并另列整版相对旧主干总成本）；开启 `=1` 通过 `run_abi_tests.ps1` 与 `check_standalone.ps1`。 |

---

## 五、分阶段合入与放行门禁（总控执行清单）

1. **Phase 0 放行（`contract-prep` → `main`，D1～D2）**
   - 交付：头文件布局冻结、ABI v2 升版、Python EKF FFI 同步与布局校验、库内位置式夹具迁移、两仓基线确认。
   - 门禁：`run_tests.ps1` + `check_standalone.ps1`（FLOAT/FIXED）+ ABI 错配负测全绿；发布契约 SHA 通知 4 位负责人创建工作树。
2. **合入 1（`observer-hardening` → `main`，D8～D13）**
   - 门禁：O-1～O-7 全通过 + G431/AT32 实机时序（AT32 须含同口径基线对照）与 5562 堵转限流验证通过。
3. **合入 2（`motor-tuning` → `main`，D11～D17）**
   - 门禁：基于合入 1 SHA 复验 M-1～M-7 全通过 + G431 FIXED SMO 软件过流裁剪零增量及开启态最坏退出 `< 8436 tick` 实测通过。
4. **合入 3（`virtual-motor` → `main`，D12～D19）**
   - 门禁：基于合入 2 SHA 复跑 V-1～V-6 全通过 + `check_standalone.ps1` 导出包全绿。
5. **合入 4（`commissioning` → `main`，D14～D21）**
   - 门禁：基于合入 3 SHA 与虚拟电机完成 C-1～C-5 全量负例联调；有源功能上板前单独核验目标板独立过流、ADC 失联关桥、PWM 生效区间与首轮单拍台架数据后放行。
