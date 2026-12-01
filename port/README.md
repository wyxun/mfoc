# MFOC Port 接入

`include/mfoc_port.h` 定义电流、母线、位置、时钟和 PWM 的接口、
单位与调用时机。[接口契约](../docs/port-contract.md)

`template/mfoc_port_template.c` 提供可复制的接口实现。
`template/motor_template.h` 提供电机参数与基值的填写示例。
`template/mfoc_config_template.h` 汇总常用编译选项，
`template/mfoc_app_template.c` 示范前台服务与采样中断的接入顺序。
项目可通过 `MFOC_PROJECT_CONFIG` 编译宏为所有编译单元指定配置头，
也可将模板中的选项改成构建系统的统一编译定义。

接入新板时，先配置采样、PWM 和位置输入，再实现 Port。应用初始化
后调用 `mfoc_motor_Init()`，前台调用 `mfoc_motor_Run()`，每个完整
电流采样帧在控制中断中调用一次 `mfoc_motor_Step()`。
