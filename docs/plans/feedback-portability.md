# 换电机时有感与无感算法的适配范围（评审稿）

发布目标是让使用者在明确的板级条件、电机模型和工作范围内，通过电机参数、项目整定和传感器标定接入第二台电机。用总线读错、低速无法接管或启动电流不足等具体原因指导调试。发布证据按电机、反馈、数值后端与负载记录。[当前换电机配置指南](../configuration.md) · [实机支持矩阵](../support-matrix.md)

## 当前实现的边界

| 路径 | 开发者已能配置 | 要公开说明的边界 |
| --- | --- | --- |
| Hall / Encoder | Hall 六个码及不等宽扇区入口、超时；编码器方向、电零位、滤波、超时；Motor 极对数 | Hall 解码器接受 1～6。不同码制须在板级规范化，并与保护逻辑使用同一口径。编码器依赖新鲜的单圈机械角和已建立的电参考。只启用 POSITION 时，反馈不依赖无感等电感模型。[Hall](../../position/src/mfoc_hall.c) · [Encoder](../../position/include/mfoc_encoder.h) |
| SMO / Flux | SMO 的滤波、滑模增益、电流误差边界和限幅；Flux 的观测增益和 PLL；两者有独立的实例配置 | 两个 Init 都要求传入的标幺 Ld 与 Lq 相等。SMO 的测速窗由采样率按约 1 ms 导出。Flux 在 FIXED 下还检查系数量化后的可表示性。配置可成功初始化和实际转速下能可靠接管，分别验收。[SMO](../../position/src/mfoc_smo.c) · [Flux](../../position/src/mfoc_flux.c) |
| EKF | 噪声、初始协方差、最低有效速度及方差上限 | 当前为 FLOAT 等电感模型。G431 + 2804 已有接管数据，约 16 电度的稳态角差、冷启最重拍与堵转恢复仍属诊断项。[EKF](../../position/src/mfoc_ekf.c) · [支持矩阵](../support-matrix.md) |
| HFI | 构建时覆盖注入幅值、响应/凸极阈值、凸极符号、PLL、锁定和极性探测；八拍载波由模块管理 | 电机和采样链须提供能从噪声中分辨的方向响应。2804 曾将注入提高至 0.12 PU，尚未锁定；可用凸极响应是否足够仍缺定轴证据。其他电机需重新实测。[HFI 参数](../../position/include/mfoc_hfi.h) |
| 启动、接管与 PI | 按项目设置 d/q 与速度 PI、限流、开环加速度、接管最低速度、角差/速度差窗、持续时间 | 电机参数本身不决定负载惯量、采样时延或可观测最低速度。换负载、速度环分频或板级采样时须重验；每个 PI 的积分系数含对应更新周期。所有编入的 SMO、Flux、EKF 在初始化时均校验模型，即便只作诊断旁路。[接管配置](../../motor/include/mfoc_sensorless_start_config.h) · [Feedback 初始化](../../motor/src/mfoc_feedback.c) |

例如，一台新电机已有可靠 Hall 表，测得 Ld 和 Lq 明显不同，可以先用当前的纯 POSITION 构建验证有感控制。若把现有 Flux 同时编入，初始化会因模型不匹配而失败；项目中应保留真实的两项电感，另行选择适用模型。磁链、惯量的旋转辨识有独立的反电势门槛和已知台架缺口，外部资料或独立仪器得到的可靠参数同样可以作为反馈算法的输入。[旋转辨识](../../identification/src/mfoc_identification_rotation.c)

## 面向用户的交付与验收

1. **写清配置的归属和作用时机。** 电机 profile 写极对数、相电阻、轴电感、磁链等物理量，并注明基值；项目给出电流/速度 PI、限值、所选反馈与启动参数；Port 负责相电流换算与传感器绑定。为每个已支持的反馈给出必填项、单位、默认值、适用条件和常见 Init 失败原因。启动前检查跨模块基值、固定点可表示范围和模型匹配。建议复用现有 Init 及主机检查，不在采样 ISR 重复校验。[电机模板](../../port/template/motor_template.h)
2. **用两种明显不同的电机配置做同一套回放。** 改动限定在项目配置和 Port 的接线映射，算法源码保持同一版本。让两组输入在极对数、电气时间常数、惯量或基值上确有差异，物理模型真值独立于控制器配置。覆盖正反向启动、速度阶跃、加载/卸载、限幅恢复、低速失去有效反馈与停机。分别报告独立角度误差、接管失败原因和速度/电流边界。加入 Ld≠Lq、错极对数、旁路模型不匹配、FIXED 系数量化失败等用例。FLOAT/FIXED 按各自支持的反馈运行。[PC 示例规划](host-simulation.md)
3. **在第二台真电机上复核承诺。** 分开记录有感运行与指定无感算法的验证结果。先用可信位置参考校核正负方向和电角，再覆盖声明的转速、负载、接管与恢复，记录最坏电流和 ISR 余量。5562 的 Hall 速度环记录可用作起点；它不能替代这台电机的无感验收。启动电流、角差与恢复时间的通过门槛按项目和负载在测试前确定。[首次接线方案](motor-commissioning.md)
4. **依据失败原因决定是否扩算法。** 需要修改算法源码才能适配的案例，先保留原始记录，区别单位/接线错误、可整定参数不足以及模型缺失。只有可调物理量确实影响已支持范围时才开放新参数。要求支持显著凸极电机的无感闭环时，单列 Ld≠Lq 模型、测试电机及计算预算评审。保持既有默认快路径；变更前后比较目标固件、ISR 指令/周期和栈，开销增加先确认。

建议首版先以有感基础闭环和经验证的等电感 SMO/Flux 为目标。分开标注“可以配置”“主机已验证”和“指定工况实机通过”。项目负责人需决定显著凸极电机的无感控制是否纳入首版，以及可提供哪台电机作独立复核。

## 评审补充建议与源码加固清单

> 已拍板按**策略 3A + P0/P1 跨电机参数化全纳入**落地，详细接口契约与验收门禁见 [演进落地方案（`observer-hardening` & `motor-tuning` 分支）](implementation-plan.md)。

结合对当前源码的逐行审计，仅靠文档说明边界仍不足以保证“换电机只改配置不改源码”。以下 P0/P1 级源码卡点已纳入本轮优先加固（全部遵循**结构体零值默认向后兼容**与 **ISR 热路径零退化**原则）：

| 优先级 | 模块与源码定位 | 当前跨电机卡点 | 落地加固方案 |
| :--- | :--- | :--- | :--- |
| **P0** | [mfoc_hall.c](../../position/src/mfoc_hall.c) | 静止或极低速超过 `timeout_ms` 直接返回 `MFOC_RESULT_SAFETY` 导致误停机；单扇区测速无滤波易放大机械安装误差 | 新增 `timeout_policy`（默认 `ZERO_SPEED`：超时速度归零、角度钳位返回 `OK`，非法码仍报 `SAFETY`；AT32F413 + 5562 已确认直接切换至此默认行为）及一阶速度滤波 `speed_filter_alpha`。 |
| **P0** | [mfoc_smo.c](../../position/src/mfoc_smo.c) · [mfoc_flux.c](../../position/src/mfoc_flux.c) · [mfoc_ekf.c](../../position/src/mfoc_ekf.c) | 强制 `ld == lq` 精确相等，导致自带辨识测出 2%～5% 正常误差后直接被 `Init` / `ApplyModel` 拒收 | **策略 3A**：引入可配小容差 `saliency_tol`（默认 `0.05f`），容差内取等效电感 `(ld + lq) / 2` 通过，超容差仍拒绝；强凸极 IPM 扩展观测器单列后续专项。 |
| **P0** | [mfoc_identification_rotation.c](../../identification/src/mfoc_identification_rotation.c) · [mfoc_identification_inertia.c](../../identification/src/mfoc_identification_inertia.c) | 升速时间、目标转速比、最小 EMF、电流稳态窗及惯量激励上限（`0.006f`）大量魔数写死在 `.c` 内，且失败原因黑盒 | 全部抽成 `#ifndef` 可覆写宏（保留兼容默认值），并新增 `mfoc_identification_fail_reason_t` 明确回报失败阶段与原因。 |
| **P0** | [mfoc_motor.c](../../motor/src/mfoc_motor.c) · [mfoc_motor_config_internal.h](../../motor/include/mfoc_motor_config_internal.h) | `MFOC_MOTOR_FAULT_OVERCURRENT` 枚举从未在 `Step` 内触发；`MFOC_MOTOR_RS_MIN_PU = 0.05f` 误拒低压低阻大电流电机 | 新增编译裁剪开关 `MFOC_MOTOR_SW_OVERCURRENT_ENABLE`（默认 `0` 零指令开销，保护 G431 极限退出余量）；开启后按实例配置 `i_fault` 与 `i_fault_samples`（3 次绝对值比较，正常帧/启停自动清零计数）；默认 `RS_MIN_PU` 放宽至 `0.005f`。 |
| **P1** | [mfoc_smo.c](../../position/src/mfoc_smo.c) | 测速窗写死 1 ms（且计数器为 8 位）且无滤波；`valid` 仅判 `speed != 0` 易被静止噪声误触发；`h / boundary / i_limit` 卡死 `<= 1.0` | `speed_span`/`speed_count` 升宽为 `uint16_t`；`mfoc_smo_cfg_t` 新增 `speed_window_us`、`speed_filter_alpha`、`min_bemf`，放宽增益上界至 `MFOC_SMO_PARAM_MAX_PU`（默认 `4.0f`），补测非等分频重拍。 |
| **P1** | [mfoc_sensorless_start.c](../../motor/src/mfoc_sensorless_start.c) · [mfoc_motor.c](../../motor/src/mfoc_motor.c) | 接管最低速与运行最低速共用 `MFOC_START_MIN_SPEED_PU`（默认 0.4 PU）；`align_time_ms` 为全局宏；`blend_turns` 仅支持整数圈/秒 | 全部启动接管参数结构体化入 `mfoc_motor_cfg_t`；拆分 `handover_min_speed_pu` 与 `run_min_speed_pu`；融合速率改为 `mfoc_scalar_t` 并防零步长死循环。 |
| **P1** | [mfoc_flux.c](../../position/src/mfoc_flux.c) · [mfoc_openloop.c](../../motor/src/mfoc_openloop.c) | FIXED Q15 下低磁链/高采样率易系数下溢报错；大惯量极慢加速度 `openloop` 整除截断成 0 | Flux FIXED 按量纲分字段定标（防止小磁链放大 `pll_kp` 溢出 Q30）并对 `psi_s` 做亚 Q15 精度保持防截断，以目标固件实测周期与退出线验收；OpenLoop 改用高精余数累加器推进斜坡。 |
| **P1** | [mfoc_hfi.h](../../position/include/mfoc_hfi.h) · [mfoc_hfi.c](../../position/src/mfoc_hfi.c) | 配置纯靠编译宏（与 SMO/Flux/EKF 风格割裂）；`TRACK` 态单拍毛刺即永久锁死 `FAILED` | 新增 `mfoc_hfi_cfg_t` 与 `mfoc_hfi_InitWithConfig()`（保留旧 Init 兼容）；新增连续失锁去抖计数 `unlock_limit`（默认 3 个载波周期）。 |
| **P2** | [mfoc_pi.h](../../control/include/mfoc_pi.h) · [mfoc_pi.c](../../control/src/mfoc_pi.c) | 换电机时需手工换算标幺电流环 PI 初值 | 新增离线纯计算辅助 `mfoc_pi_SuggestCurrentGains()`，按 `Rs / L` 与目标带宽一键生成稳定初始增益，不进入 ISR。 |
