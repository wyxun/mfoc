# MFOC 变更记录

## Unreleased

- G431 以 20 kHz 在相邻两个采样顶部之间执行控制。PWM 命令通过预装载统一生效。观测和辨识使用实际生效区间对应的模型电压。
- MODUS 宿主的 AT32F413 适配提供霍尔边沿捕获、Break 关断、可选母线更新及 BLDC5562D048 的 24 V Hall 配置。库与硬件通过静态 Port 对接。
- Ld/Lq 实验使用正负脉冲累计。磁链、惯量和 HFI 的台架验证进度记录在支持矩阵。
- Motor 提供辨识启动和结果查询接口。初始化暂存范围已缩小，失败保留原对象。
- 观测器和 Motor 的运行实例布局统一升级到 ABI v3。升级时请用相同配置重新编译应用、Port 和库。链接时也会检查接线标定和软件过流两个开关，默认均为 0。
- 新增 `mfoc_encoder_CountToBam32` 和 `mfoc_motor_GetOpenLoopAngle`。Motor 支持按实例设置对齐及无感接管参数，`mfoc_pi_SuggestCurrentGains` 可在前台根据 Rs、轴电感及所选带宽求电流 PI 建议值。
- Hall 默认超时后保持扇区内角度并报告零速；依赖旧故障行为时选 `MFOC_HALL_TIMEOUT_FAULT`。SMO、Flux、FLOAT EKF 默认容许 5% 的轴电感差。HFI 支持实例整定和连续坏组失锁。
- 新增双电机 dq-RK4 主机回放，以及可选的接线、Hall 与编码器标定。两块功率板对本次变更的验证范围见支持矩阵。
- MFOC 源码包包含独立主机示例、接入文档和文件 SHA-256 清单。

实机覆盖范围与软件回放范围见 [发布支持矩阵](docs/support-matrix.md)。
