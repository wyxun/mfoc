# MFOC

MFOC 是面向 PMSM 的 C11 矢量控制库，支持 FLOAT 和 FIXED。库提供 d/q 电流环、速度环、编码器和 Hall 位置处理、Flux / SMO / HFI / EKF 观测器、启动接管及参数辨识。EKF 仅支持 FLOAT。已验证的板型、电机、工况和仍在验证的功能见[支持矩阵](docs/support-matrix.md)。

## 先在 PC 上运行

在本仓库根目录用 GNU Make 和 GCC 执行以下命令。Windows 使用 `mingw32-make`。

```sh
make -C examples/host_sim virtual NUMERIC=FLOAT
make -C examples/host_sim virtual NUMERIC=FIXED
make -C examples/host_sim NUMERIC=FIXED BACKEND=POSITION IDENTIFY=1
```

前两项以 dq-RK4 电机模型回放正负电流阶跃，第三项用电阻负载验证 Rs 辨识。运行 `make -C examples/host_sim virtual-matrix` 可进一步核对双电机的 Hall、Encoder、无感接管和 PWM 延迟。[示例与场景命令](examples/host_sim/README.md)

## 在自己的 MCU 项目中使用

1. 将本库作为源码或 Git submodule 引入工程。GNU Make 工程可包含 `mfoc/mfoc.mk`，编译 `MFOC_SOURCES` 并使用 `MFOC_INCLUDES`。其他构建系统可使用同一份源码与头文件目录清单。
2. 从项目配置模板选择采样频率、数值格式和反馈源，用 `MFOC_PROJECT_CONFIG` 让应用与库读取同一份项目配置。设置电机、基值和 PI 参数。使用自定义电机头时，将 `MFOC_MOTOR_CONFIG_FLAGS` 加入所有相关编译单元。[配置说明](docs/configuration.md) · [配置模板](port/template/mfoc_config_template.h) · [电机模板](port/template/motor_template.h)
3. 依据硬件实现一个静态 Port，负责 ADC 帧、母线、单调时钟、PWM、故障关断和已启用的位置输入。采样到 PWM 生效的关系须与控制算法使用的电压区间一致。[Port 契约](docs/port-contract.md) · [Port 源码模板](port/template/mfoc_port_template.c)
4. 保持桥关闭并初始化硬件，调用 `mfoc_motor_Init()`。在前台调用 `mfoc_motor_Run()`，每个完整 ADC 帧在控制中断中调用一次 `mfoc_motor_Step()`。裸机模板演示了提交命令、启停和故障恢复。模板里的板级钩子和整定值由集成项目提供。[裸机应用模板](port/template/mfoc_app_template.c) · [接入步骤](docs/getting-started.md)

## 与 MODUS 集成

`modus_template` 将本仓库固定为 `mfoc/` 子模块。其 `class/mfoc/` 是应用接入示例，`peripheral/mfoc/` 维护共用的采样中断和母线交接，`peripheral/<chip>/mfoc/` 绑定具体芯片与功率板，`target/<chip>/` 提供目标整定，`src/motors/` 存放电机物理参数。这些目录由宿主维护。裸机工程可直接使用上一节的接口接入。使用宿主 perfc 状态机时，库与应用统一定义 `MFOC_USE_PERFC_FSM=1` 并提供 perfc 头文件。独立构建默认采用库内 C11 状态机。[MODUS 宿主工程](https://github.com/wyxun/modus_template) · [可选状态机接口](include/mfoc_pt.h)

## 模块与验证

| 要做的事 | 入口 |
| --- | --- |
| 使用数学、PI 和调制 | [公共头文件](include/mfoc.h) · [PU 单位和数值范围](docs/numeric-contract.md) |
| 配置电机、启动接管和辨识 | [Motor 公共接口](motor/include/mfoc_motor.h) · [框架与单拍数据流](docs/framework.md) |
| 选择控制角和反馈 | [Feedback](docs/modules/feedback.md) · [Encoder](docs/modules/encoder.md) · [Hall](docs/modules/hall.md) · [Flux](docs/modules/flux.md) · [SMO](docs/modules/smo.md) |
| 调试新电机的相线、电流极性与位置传感器 | [电流脉冲](commissioning/include/mfoc_comm_pulse.h) · [Hall](commissioning/include/mfoc_comm_hall.h) · [Encoder](commissioning/include/mfoc_comm_encoder.h) · [适用范围](docs/support-matrix.md) |
| 增加板级实现和观测器 | [Port 目录](port/README.md) · [扩展指南](docs/extension-guide.md) |
| 运行回归与核对发布包 | [主机回归入口](tests/scripts/run_tests.ps1) · [交付核对](docs/release-v1-checklist.md) · [变更记录](CHANGELOG.md) |

在 PowerShell 中运行 `./tests/scripts/run_tests.ps1`，可执行算法、Motor、独立链接、配置错配和示例回归。`./tests/scripts/check_standalone.ps1 -Quick` 用导出后的独立副本编译模板并验证两种数值格式的基本接入。

本项目采用 [Apache License 2.0](LICENSE)。
