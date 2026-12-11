# Flight 模型化开发

工程采用 FMT 的模块结构。每个模块有一个初始化入口，每个实现目录拥有自己的 SLX、参数、初始化和专用子模型。公共 Bus 在 [bus](bus) 下各有一个同名定义文件。

| 模块 | 默认实现 | 仿真时调整哪里 |
| --- | --- | --- |
| FMS | [QUAD_X4-FMS](model/FMS/QUAD_X4-FMS) | [fms_default_config.mat](model/FMS/QUAD_X4-FMS/fms_default_config.mat) 中调整目标偏航和初始状态，[Flight_FMS.slx](model/FMS/QUAD_X4-FMS/Flight_FMS.slx) 中编辑状态转换 |
| Controller | [QUAD_X4-Controller](model/Controller/QUAD_X4-Controller) | [control_default_config.mat](model/Controller/QUAD_X4-Controller/control_default_config.mat) 中按名称调整 `RateKp`、`PositionKp`、`MpcQ` 等参数 |
| Plant | [QUAD_X4-Plant](model/Plant/QUAD_X4-Plant) | [vehicle_model.yaml](model/Plant/QUAD_X4-Plant/vehicle_model.yaml) 中调整阻力、接地和初始状态，[plant_default_config.mat](model/Plant/QUAD_X4-Plant/plant_default_config.mat) 中调整质量、惯量和电机参数 |
| INS | [KF-GINS](model/INS/KF-GINS) | [kfgins_config.mat](model/INS/KF-GINS/kfgins_config.mat) 中调整传感器启用项、采样周期、测量标准差、杆臂和滤波器参数 |
| 仿真任务 | [MILSIM.slx](simulation/MILSIM.slx) · [DataSIM.slx](simulation/DataSIM.slx) | [simulation_default_config.mat](simulation/profiles/QUAD_X4/simulation_default_config.mat) 中调整起飞高度、操作时间和仿真时长 |

FMS 的 `LandingDetection` 包含着陆判定与记忆，`ModeAndDirective` 包含模式 Stateflow 和指令总线，`FirmwareAlgorithms` 收纳供固件导出的操作权与失效保护图。控制器的 `PositionLoop_20ms`、`AttitudeCommand`、`BodyRateLoop_1ms`、`MotorAllocation` 和 `ControlEnable` 都在 `Flight_Control.slx` 内。MILSIM 和 DataSIM 共用 [Flight_MBDCore](lib/Flight_MBDCore.slx)，其中通过总线连接 FMS 和 Controller。

仿真入口、场景参数和回放记录位于 [simulation](simulation)。运行、初始化和回放读入脚本集中在 [script/simulation](script/simulation)，共用组合模型位于 [lib](lib)，通用日志工具位于 [utils/log_parser](utils/log_parser)。固件生成入口及接口模板位于 [script/codegen](script/codegen)，回归与接口对照位于 [tests/mbd](tests/mbd)。

## 模块 Bus

| Bus | 模型连接 |
| --- | --- |
| [FlightOperationBus](bus/FlightOperationBus.m) | MILSIM 和 DataSIM 的指令输入送入 FMS |
| [FlightNavigationBus](bus/FlightNavigationBus.m) | KF-GINS 的导航结果送入 FMS 和 Control，旧导航记录可直接回放 |
| [FlightDirectiveBus](bus/FlightDirectiveBus.m) | FMS 的目标、控制许可和状态送入 Control 或仿真记录 |
| [FlightControlBus](bus/FlightControlBus.m) | Control 的推力需求和诊断送出控制模型 |
| [FlightActuatorBus](bus/FlightActuatorBus.m) | MILSIM 的施加推力送入 Plant |
| [FlightEnvironmentBus](bus/FlightEnvironmentBus.m) | MILSIM 的风、外力矩和环境设置送入 Plant |
| [FlightPlantStateBus](bus/FlightPlantStateBus.m) | Plant 刚体状态用于 MILSIM 合成传感器观测 |
| [FlightGroundContactBus](bus/FlightGroundContactBus.m) | Plant 的离地间隙用于标记接地状态 |
| [FlightImuBus](bus/FlightImuBus.m) | 1 kHz 陀螺与加速度计观测 |
| [FlightGnssBus](bus/FlightGnssBus.m) | 10 Hz 天线位置、速度及各自有效标志 |
| [FlightBarometerBus](bus/FlightBarometerBus.m) | 50 Hz 气压相对高度 |
| [FlightMagnetometerBus](bus/FlightMagnetometerBus.m) | 100 Hz FRD 磁场及航向标准差 |

## 运行和更新

打开 [Flight_Matlab.prj](Flight_Matlab.prj) 可以自动初始化，工程元数据位于 `.SimulinkProject`。也可以从 MATLAB 工程根目录运行。

查看控制器时，在项目快捷方式中点击 **控制器**，或打开 [Flight_Control.slx](model/Controller/QUAD_X4-Controller/Flight_Control.slx)。主图顶部可直达 NMPC、姿态、角速度、ADRC、电机分配和固件专用算法。

```matlab
Flight_Matlab_Init
open_system('MILSIM')
open_system('DataSIM')
verify_flight_simulation
```

修改参数后运行模块入口即可刷新已打开的模型，例如 `control_init` 同时刷新快环和 NMPC，`plant_init` 刷新 Plant 和动力学。日常算法改动保存在 SLX 中。生成代码时，从已保存的 FMS 和控制器主模型提取固件接口子系统，临时导出模型放在 `work`。

从模板重建模型时运行 `build_mbd_models`，可选 `fms`、`control`、`ins`、`entries` 等阶段。重建会重写目标 SLX。各模块的建模逻辑位于 [script/modeling/+flightmodel](script/modeling/+flightmodel)，模板位于 [script/modeling/source](script/modeling/source)，调参文件随对应实现存放。
Plant 的 `vehicle_model.yaml` 沿用 JSON 兼容的语法。

默认组合在 [flight_simulation_profile.m](script/simulation/flight_simulation_profile.m) 中选择。同一模块的实现按文件夹隔开，复用其约定的主模型名、端口和 `*_model_init.m` 入口即可切换。比如在 `model/Controller` 下已有 `My-Controller` 实现时，可执行：

```matlab
Flight_Matlab_Init(struct('Controller',"My-Controller"))
run_flight_simulation("MILSIM")
```

组合切换时，MATLAB 重新绑定已保存的模型引用。调参版本也可以使用同样的方式隔离到自己的实现目录。

MILSIM 的 Plant 在 [FMT_QuadPlant](model/Plant/QUAD_X4-Plant/FMT_QuadPlant.slx) 内完成状态保存、RK4 积分和四元数归一化。四个 RK4 阶段调用同一个 [FMT_PlantRHS](model/Plant/QUAD_X4-Plant/FMT_PlantRHS.slx)，其中包含电机响应、旋翼力和力矩、刚体动力学、接地四个子系统。Plant 接收 `FlightActuatorBus`、`FlightEnvironmentBus`，输出 `FlightPlantStateBus`、`FlightGroundContactBus` 和四元数归一化前的模长。MILSIM 把 Plant 真值转成传感器观测，KF-GINS 从观测计算导航。`ins_init` 可重新加载滤波参数。

[Flight_KfGins.slx](model/INS/KF-GINS/Flight_KfGins.slx) 保留 KF-GINS-Matlab 的双样本惯导解算和误差传播。在上游 21 个误差状态基础上加了气压高度偏置。GNSS 位置、GNSS 速度、气压高度和磁航向分别做创新检验。仿真依照输入采样时刻更新，固件的异步延迟重放和实际设备准入属于 Flight 固件。

### Plant 开环验证与辨识参数

`run_plant_simulation` 接收从零开始、与 500 μs 积分节拍对齐的时间和四路推力指令（N）。输出 `yout` 包含 Plant 真值、接地信息和归一化前的四元数模长。开环默认关闭接地，可用 `Environment=struct('GroundEnabled',1)` 开启。

```matlab
Flight_Matlab_Init
time = (0:0.002:0.2)';
thrustN = 2 * ones(numel(time),4);
out = run_plant_simulation(time,thrustN,Parameters=struct('MotorTimeConstantS',0.04));
```

可覆盖 `MassKg`、`InertiaKgM2`（3×3）、`MotorThrustCoefficient`、`MotorTimeConstantS`、`DragNEDKgPerS`（三轴）和 `RateDampingNmS`。确认后的辨识值可写入 [vehicle_model.yaml](model/Plant/QUAD_X4-Plant/vehicle_model.yaml) 的 `identified_parameters`，再运行 `plant_init` 使 MILSIM 和开环共用新参数。单次 `Parameters` 覆盖优先于 YAML。

## 与 Flight 固件同步开发

在 Simulink 或 Stateflow 中修改并保存模型，再从工程根目录运行同步脚本。默认对接同级 `Flight`，可用 `-FlightRoot` 指定另一个固件工作树。

```powershell
pwsh -NoProfile -File script/codegen/sync_flight_mbd.ps1
```

同步脚本先跑 MILSIM 和 DataSIM，再用 Embedded Coder 生成代码，针对指定 Flight 的接口跑 Host 行为对照和 Cortex-M7 编译。通过后输出 `FLIGHT_MBD_BUNDLE`，可带 `-Build` 在指定固件工作树中完成链接，也可把输出路径带给 SCons。

```powershell
$env:FLIGHT_MBD_BUNDLE = '<同步脚本输出的绝对路径>'
scons -Q
```

SCons 通过环境变量选用生成包，常规构建使用固件原生实现。同步只生成固件实际选用的接口模型。生成包记录验证时的 Flight 提交及相关原生实现和接口摘要。相关源文件变化后重新执行同步脚本即可更新。生成包和中间文件都位于 `work/mbd_codegen`，其中的 C 来自保存的模型和接口适配模板。

单独生成模型 C 时可在 MATLAB 中运行以下命令。

```matlab
Flight_Matlab_Init
generate_flight_mbd_code
```

生成的源码放在 `work/mbd_codegen/arm_stm32`，Simulink 缓存放在 `work/simulink`。手写 C 集中在 [固件接口适配](script/codegen/firmware) 和 [ABI 对照测试](tests/mbd)。参考轨迹的底层时钟转换由 Flight 提供。

生成、校验和固件暂存脚本共用一份 [固件接口清单](script/codegen/firmware/ports.json)，其中记录模型、源文件模板和用于对照的固件实现。

历史 SIL 的模型、回放和 MEX 源码可从本仓库提交 `ec6ea95` 取回，其验证使用的 Flight 版本为 `00a33077`。当前工程的仿真入口为原生 MILSIM 和 DataSIM。

只导出模型的 C 时使用 `generate_flight_mbd_code(PackageFirmware=false)`。固件编译阶段从 Flight 自己的源目录读取接口头文件。

| 固件函数 | 对应模型 |
| --- | --- |
| `fms_land_tick` | `Flight_FMS/LandingDetection/LandedDetector` |
| `fms_authority_update` | `Flight_FMS/FirmwareAlgorithms/Flight_OperatorAuthority` |
| `fms_failsafe_update` | 同步构建使用 Flight 的原生实现，`Flight_FMS/FirmwareAlgorithms/Flight_FailsafeDecision` 保留为独立候选 |
| `control_sample_reference*` | `Flight_Control/FirmwareAlgorithms` 内的 `Flight_ReferenceGrid` 和 `Flight_ReferenceCurve` |
| `control_allocate_limited`、`control_allocate_from_previous`、`control_inverse4` | `Flight_Control/MotorAllocation/X4_ControlAllocation/X4Allocator` 和 `Flight_Control/FirmwareAlgorithms/Flight_X4Inverse` |
| `rate_adrc_torque` | `Flight_Control/BodyRateLoop_1ms/RateObserver` |

整模块固件迁移仍待完成。FMS 还需迁移任务事务、围栏、原点重置及执行许可。Control 还需迁移生产 NMPC、实时调度、上下文检查及 M7 回执。

## DataSIM 记录

```matlab
file = fullfile(pwd,"simulation","recordings","my_run.mat");
mil = run_flight_simulation("MILSIM",file);
replay = run_flight_simulation("DataSIM",file);
```

`Flight-MBD-Sensors/1` 日志保存 `t`、`sensors`、`navigation`、`commandTime`、`commands`。DataSIM 把 `sensors` 送进同一个 KF-GINS，从原始观测重新计算导航。`Flight-MBD-Navigation/1` 日志继续通过已解算导航通道回放。`t` 的采样间隔是 500 μs，指令间隔为 20 ms。

| `sensors` 列 | 内容 |
| --- | --- |
| 1–8 | 时间 s、角速度 FRD rad/s、比力 FRD m/s²、IMU 有效位 |
| 9–22 | GNSS 纬度和经度 rad、椭球高 m、NED 速度、NED 位置和速度标准差、位置和速度有效位 |
| 23–25 | 气压相对高度 m、标准差、有效位 |
| 26–30 | 磁场 FRD μT、航向标准差 rad、有效位 |
| 31–32 | 有符号离地间隙 m、传感器回放模式标志 |

`FusionCounts` 六列依次是 IMU 传播、GNSS 位置、GNSS 速度、气压更新、磁航向更新和拒绝更新的累计次数。

前三路输出依次为四路推力需求 N、FMS 状态和 NED 目标 m。MILSIM 还输出 Plant 状态与导航记录。
