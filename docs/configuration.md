# 配置与头文件

项目配置选择环路、反馈、基值和采样频率，电机参数给出物理模型。板级代码将 ADC 和位置测量值换算成相应单位。

| 谁设置 | 设置位置 | 内容 |
| --- | --- | --- |
| 项目构建者 | 构建参数和 `mfoc_config.h` | 设置速度环频率，选择位置反馈及库功能。整个构建统一定义 `MFOC_NUMERIC_FLOAT=1` 或 `MFOC_NUMERIC_FIXED=1`，`MFOC_MOTOR_CONFIG` 选择电机配置。所有参与链接的编译单元使用一致配置。 |
| 电机应用作者 | 电机 profile 和 `mfoc_motor_cfg_t` | 示例 profile 提供电流基值 mA、电压基值 mV、电频率基值 Hz，以及电机固有的极对数。应用填写三个基值字段和 `params.pole_pairs`，Motor_Init 在初始化 Port 时转交。 |
| 板级移植者 | 目标构建配置、`mfoc_port.c` 和板级驱动 | 统一设置控制频率、计时器频率和调制上限。配置 ADC 通道、满量程、极性、母线分压、PWM 更新点和传感器参数。 |
| 算法调试者 | 对应模块的默认值和项目编译宏 | 按需覆盖 Flux、HFI 增益、EKF 噪声参数和辨识实验参数。 |

例如，使用 G431 编码器闭环时，让目标中所有 MFOC 源文件看到以下构建选项。

```text
-DMFOC_FEEDBACK_ENABLE_POSITION=1
-DMFOC_FEEDBACK_BACKEND=MFOC_FEEDBACK_POSITION
```

同一个位置提供者也可用于观察。保留 `MFOC_FEEDBACK_ENABLE_POSITION=1`，将主反馈设为已启用的 SMO，再用 `MFOC_FEEDBACK_OBSERVE_POSITION=1` 请求 Feedback 在控制拍旁读物理位置。常规闭环仍取 SMO 的输出。纯无感板可设 `MFOC_FEEDBACK_ENABLE_POSITION=0` 并选择相应的无感后端。旧项目的 `MFOC_FEEDBACK_ENABLE_ENCODER`、`MFOC_FEEDBACK_ENCODER` 是兼容名称。

启动、SMO、Flux 和 EKF 可在同一构建里使用各自 Init 配置中的采样率和基值。启用 HFI 或 Motor 辨识时，两者在编译期使用选定电机配置的电频率基值，采样率取 `MFOC_MOTOR_RUN_FREQ_HZ`。示例应用用同一份电机配置初始化 Motor。

<a id="board-settings"></a>

## 板级配置与控制频率

| 项目 | G431 | AT32F413 |
| --- | --- | --- |
| 控制频率 `MFOC_MOTOR_RUN_FREQ_HZ` | `STM32G431_CONTROL_HZ ?= 20000` | `AT32F413_CONTROL_HZ ?= 20000` |
| perfc 计时频率 `MFOC_PERFC_HZ` | 170 MHz | 200 MHz |
| 调制上限 `MFOC_CORE_M_MAX` | `0.55f` | `0.35f` |

在 MODUS 宿主中运行 `make.bat` 时，可以通过对应目标的 `*_CONTROL_HZ` 变量设置控制频率。例如 `make.bat TARGET_CHIP=stm32g431 STM32G431_CONTROL_HZ=20000`。更改频率时，确认定时器能产生该频率，且 PWM、ADC 触发和采样 ISR 步长一致，再核对 PI 的离散系数。perfc 计时频率应与移植实际使用的 tick 源一致。G431 目标（宿主工程 `target/stm32g431/target.mk`） · AT32F413 目标（宿主工程 `target/at32f413/target.mk`）

接入独立工程时，为应用和库统一提供板级控制频率与调制上限。例如，目标可提供 `-DMFOC_MOTOR_RUN_FREQ_HZ=20000U` 和 `-DMFOC_CORE_M_MAX=0.35f`。库内的回退值是 20 kHz 和 `0.55f`。耗时诊断的计时频率、开关和预算由应用及目标设定。[移植模板](../port/template/mfoc_port_template.c)

项目设置的速度环频率须为实际控制频率的整数分频，默认 1 kHz。20 kHz 控制频率下，每 20 拍运行一次速度环。填 `0` 会禁用示例应用的速度模式。控制与速度周期换算、速度环分频和编译期检查由库内头文件提供。[库内配置](../include/mfoc_config_internal.h)

<a id="motor-profile"></a>

## 编译时选择电机配置

从模板复制电机参数头，按 `mfoc_motor_params_t` 的字段填写极对数、
相电阻、Ld、Lq、磁链和惯量。项目按功率板与电机设置电流、电压和
电频率基值。[电机配置模板](../port/template/motor_template.h)

在集成项目的 Makefile 中指定电机参数头，路径相对于构建工作目录，也可填写绝对路径。以下示例假定库位于项目的 `mfoc/` 子目录。

```make
MFOC_MOTOR_CONFIG := config/my_motor.h
include mfoc/mfoc.mk
CPPFLAGS += $(MFOC_INCLUDES) $(MFOC_MOTOR_CONFIG_FLAGS)
```

GNU Make 工程在包含 `mfoc.mk` 前设置 `MFOC_COMMISSIONING_ENABLE := 1`，或在
命令行运行 `make MFOC_COMMISSIONING_ENABLE=1`。这一项同时选入五个标定源文件，
并通过 `MFOC_INCLUDES` 向应用、库和 Port 传递相同配置。默认值和显式 `0`
均省去这五个对象。C 代码先包含 `mfoc_config.h` 或 MFOC 公共头，再读取开关。
若项目配置头或编译器 `-D` 也定义了该宏，其值须与 Make 选择一致。
按对象增量构建的宿主须将该选项纳入构建目录名或配置戳，切换时重建受影响对象。
其他构建系统仍可用项目头或统一的 `-DMFOC_COMMISSIONING_ENABLE=1` 启用，
并按 `mfoc.mk` 的显式清单添加源文件。

独立库可以省略 `MFOC_MOTOR_CONFIG`，通过 `mfoc_motor_Init()` 传入实际电机参数。若启用 HFI 或辨识，电频率基值还要与同一构建的编译期设置一致（默认 400 Hz）。自己的 Makefile 可使用 `mfoc.mk` 提供的 `MFOC_MOTOR_CONFIG_FLAGS`。使用其他构建系统时，给库和应用统一定义 C 宏 `MFOC_MOTOR_CONFIG`，宏值为所选头文件的路径字符串。[选择入口](../include/mfoc_motor_config.h)

## 换电机时怎样选择和整定反馈

先用新电机的极对数、相电流峰值基值、电压基值和电频率基值建立一套单位。速度基值用电 Hz；机械转速从 rpm 换算成电 Hz 时乘极对数、除以 60。通过 `mfoc_motor_cfg_t` 设定 d/q 电流 PI、速度 PI、允许的电流和速度。每个 PI 的 `ki_ts` 已含其自身更新周期。速度 PI 输出的单位是电流 PU，电流 PI 输出的单位是电压 PU。板级 ADC 增益、电流符号、PWM 生效区间与硬件过流保护由 Port 所在项目确认。[数值契约](numeric-contract.md) · [Motor 配置](../motor/include/mfoc_motor.h) · [PI 配置](../control/include/mfoc_pi.h)

| 反馈 | 换电机时实际可设置的内容 | 选型与验收条件 |
| --- | --- | --- |
| Encoder | 初始化参数包括方向、电零位、速度滤波和超时。Port 提供机械角、采样时刻和极对数 | 相邻有效样本的机械位移须小于半圈才能确定方向。更换相线或传感器安装方向后复核电零位。[Encoder](modules/encoder.md) |
| Hall | `mfoc_hall_cfg_t` 设置六个码、扇区入口、速度基值、测速滤波和超时策略 | 默认超时后在当前扇区保持角度，返回零速。需要超时报错的项目显式选 `MFOC_HALL_TIMEOUT_FAULT`。手转核对码序，电零位另需相位参考。[Hall](modules/hall.md) |
| SMO | `feedback.smo` 设置采样率、滑模校正、速度窗、滤波及最低反电势 `min_bemf` | 最近完整窗的速度非零且反电势达到门槛时发布有效估计。接管还须满足速度、角差与持续时间。[SMO](modules/smo.md) |
| Flux | `feedback.flux` 设置采样率、观测增益和 PLL 增益。模型需要正的相电阻、电感和永磁磁链 | 修正后的磁链非零即可产生有效输出。用独立参考检查角差与实际接管。[Flux](modules/flux.md) |
| EKF | FLOAT 的 `feedback.ekf` 设置采样频率、Q/R/P0、最低有效速度和角度、速度方差上限 | 模型需要正的相电阻、电感和永磁磁链。低速有效性受反电势和协方差约束，静止时初始电角须有其他取得途径。[EKF](../position/include/mfoc_ekf.h) |
| HFI | 通过 `feedback.hfi` 设置注入幅值、响应与凸极门槛、PLL 和锁定条件，零字段采用项目的宏默认值 | 八拍载波与解调时序固定。需实测该电机可分辨的高频响应，关闭磁极识别时还有半电周歧义。[HFI](../position/include/mfoc_hfi.h) |

SMO、Flux 与 FLOAT EKF 分别用 `saliency_tol` 限定 `abs(Ld − Lq) / max(Ld, Lq)`，零字段取默认 5%。通过检查后用两轴平均电感计算观测系数，Motor 保留原始 Ld/Lq。所有编入的模型观测器均参与校验，任一拒绝时整笔模型更新保留旧值。强凸极电机需验证观测模型的适用性。[模型更新边界](numeric-contract.md)

Motor 以 `electrical_speed_base_hz` 向观测器和开环模块提供统一基值。按实例设置 `openloop.accel`、`align_time_ms` 和 `sensorless` 中的接管最低速度、角差、时间及 Iq 参数。零初始化的对齐时长和接管参数使用构建默认值。[启动配置](../motor/include/mfoc_sensorless_start.h) · [默认值](../motor/include/mfoc_sensorless_start_config.h)

反馈主后端及 HFI 的编入和极性识别由构建选择。控制实例可以持有不同 PI 或观测器参数，生产 Port 接口仍绑定一个功率级。现有旋转辨识的反电势门槛和升速窗口写在辨识实现中。各算法的实机适用范围以对应电机的验收记录为准。[Port 契约](port-contract.md) · [实机支持矩阵](support-matrix.md)

## MODUS 宿主的板与电机项目

在主工程根目录选择项目，例如：

| 功率板与电机 | Make 参数 |
| --- | --- |
| STM32G431 + 2804 | `TARGET_CHIP=stm32g431 MOTOR=2804` |
| AT-MOTOR-EVB V1.1 + BLDC5562D048，24 V Hall | `TARGET_CHIP=at32f413 MOTOR=5562` |

`src/motors/` 保存电机参数，板级整定位于 `target/<chip>/mfoc_config.h`。
Hall 表和板级适配位于 `peripheral/<chip>/mfoc/`，MODUS 共用的 ADC
控制 IRQ 位于 `peripheral/mfoc/`。独立源码包提供 Port 契约和模板。
[AT32 项目说明](https://github.com/wyxun/modus_template/blob/f8a8beaf69ae0da1609b50836441d91f58280030/mfoc/docs/validation/2026-11-20-p12-at32f413.md#bldc5562d048-的-24-v-hall-构建)

G431 参考项目通过 `MFOC_G431_FEEDBACK` 选择 Flux（默认）、SMO、HFI
或 FLOAT EKF。项目可用 C 宏 `MFOC_PROJECT_CONFIG` 指定自己的整定头，
宏值为头文件路径字符串。库和应用在读取模块回退值前加载这份配置。
[配置模板](../port/template/mfoc_config_template.h)

<a id="advanced-settings"></a>

## 模块高级参数

Flux 的观测器和 PLL 增益、EKF 的噪声和协方差、辨识的激励、限值和采样数由对应模块提供默认值。项目可在构建中覆盖已有定义，例如在 Make 目标中追加 `C_DEFS += -DMFOC_FLUX_PLL_KP=0.45f`，让库和应用看到同一值。根据实际电机与采样率验证调参结果。[Flux 默认值](../position/include/mfoc_flux.h) · [EKF 默认值](../position/include/mfoc_ekf.h) · [辨识默认值](../identification/include/mfoc_identification_algorithms.h)

HFI 注入电压可覆盖 `MFOC_HFI_VOLTAGE_PU`。阈值和 PLL 增益使用后端标量，例如在项目配置中定义 `MFOC_HFI_PLL_KP` 为 `MFOC_SCALAR(0.05f)`。载波由 HFI 模块固定为八拍。启用极性辨识时，用统一的构建选项 `MFOC_HFI_ENABLE_POLARITY=1`。[HFI 默认值](../position/include/mfoc_hfi.h)

`MFOC_MOTOR_SW_OVERCURRENT_ENABLE=1` 编入相电流软件保护。设置 `limits.i_fault`（PU，至少为 `i_max`）和 `limits.i_fault_samples`。任一相的电流幅值连续严格超过阈值达到指定帧数时，Motor 当拍 Trip 并请求关桥。正常帧清连续计数。阈值为零时停用，帧数为零时按一帧处理。该保护依赖有效 ADC 帧，硬件 Break 仍须独立工作。[Motor 限值](../motor/include/mfoc_motor.h)

## 链接配置检查

ABI v3 的链接检查覆盖 FLOAT/FIXED、反馈主后端及各项使能、辨识、模型更新、HFI 极性、PWM 预装载延迟、perfc FSM、三角函数后端、接线标定和 Motor 软件过流。升级须用一致的头文件和配置重编所有分配实例的应用、库与 Port。目标和应用依然要统一采样率、标幺基值、电机参数、增益和 C ABI 编译选项。

GNU/Clang ELF 构建每个匹配的配置合并为一个指针宽度的只读检查项（ARM Cortex-M 为 4 字节），保留原有 API 符号名称。链接应包含 `mfoc_numeric.c`。链接器须支持 GNU retain 和 COMDAT，检查在静态库与段裁剪下生效。Windows MinGW 用带配置签名的编译后符号绑定库调用与 Port，C 源码中的函数名不变。仅内联访问结构字段的 MinGW 编译单元依赖相同的构建配置。两种方式均不增加执行指令。[检查实现](../include/mfoc_abi.h)

## 使用头文件

| 头文件 | 使用方式 |
| --- | --- |
| [mfoc_config.h](../mfoc_config.h) | 配置项目常用的速度环、反馈和功能开关。项目也可用构建宏覆盖这些默认值。 |
| [mfoc.h](../include/mfoc.h) | 基础数值和控制公共入口。需要电机参数时，显式包含电机配置选择头。 |
| [mfoc_motor_config.h](../include/mfoc_motor_config.h) | 电机配置选择入口。应用和库从这里读取同一份配置。 |
| [mfoc_port.h](../port/include/mfoc_port.h) | 板级实现与库共用的函数签名、上下文、单位和失败语义。新板实现这里声明的操作。 |
| [mfoc_encoder.h](../position/include/mfoc_encoder.h) | 使用库 Encoder 的位置提供者包含此头，创建实例，通过 Init、Update、Step、CalibrateZero 操作。 |
| [mfoc_hall.h](../position/include/mfoc_hall.h) | 三路数字霍尔板填写六扇区电角度表和超时，创建实例，通过 Init、OnEdge、Step 提供物理位置。 |

G431 的 ADC 增益、分压和采样间隔随硬件或传感器调整。板级换算所用的 Q30 增益精度、已测零偏及发布槽等是实现细节。相同电机换板时，通常重配前一组板级量，继续沿用原有控制单位。实际接线见 [硬件接口移植指南](port-contract.md)。
