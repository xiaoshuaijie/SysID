# 在 Helm 工程里使用云台辨识参考包

> **历史记录**　以下内容对应拆分前的固件。当前双轴固件已移除板载辨识、采样邮箱和在线调参。配置与测试以[双轴云台使用说明](gimbal-controllers.md)为准。

这份说明对应当前 [User/helm.yaml](../../User/helm.yaml#L201) 和 [Gimbal.hpp](../../Modules/FHU-RoboMaster/Gimbal/Gimbal.hpp#L253)。Pitch 和 Yaw 的 MBC 已经接入，两个开关默认关闭。切换方法见第 6 节。自动辨识入口和专用日志导出尚未接入，拨杆不会启动扫角。

**建议先保留串级 PID，做 Pitch 慢扫和重力补偿验证。** 做完这一步就能判断补偿是否有用。等力矩标定、Yaw 位置环和采样时序都验证好，再考虑完整的模型控制。

## 1. 四个文件各自在什么时候用

| 文件 | 在哪里运行 | 输入与输出 |
|---|---|---|
| [README.md](../reference/gimbal-mbc-ident-pack/README.md) | 阅读参考 | 坐标约定、示例轨迹和增益公式。示例行程未按这台机器标定 |
| [ident_generator.hpp](../reference/gimbal-mbc-ident-pack/ident_generator.hpp#L52) | STM32 采数时 | 启动一次动作，每拍按实测时间更新两个目标角，返回该拍是否在激励段 |
| [fit_gimbal_mbc.py](../reference/gimbal-mbc-ident-pack/fit_gimbal_mbc.py#L77) | 电脑离线运行 | 读取实测角度、角速度和输入，分三步用最小二乘估算模型参数 |
| [GimbalMbc.hpp](../reference/gimbal-mbc-ident-pack/GimbalMbc.hpp#L198) | STM32 正常控制时，可选 | 根据目标误差、惯量、摩擦、重力和扰动估计，计算两轴力矩请求 |

辨识的意思是先让稳定的控制器带着机构做已知动作，测量它实际怎样动、消耗了多少驱动力，再估算动力学参数。轨迹生成器只改目标角。记录数据、切换动作和把数据导出到电脑都要由工程实现。Python 只打印参数，不会修改 YAML 或下载固件。

## 2. 对照当前工程

[app_main.cpp](../../User/app_main.cpp#L243) 调用 `XROBOT_MAIN()`。[生成文件第一行](../../User/xrobot_main.hpp#L1) 指向 `User/helm.yaml`。另一个 `User/xrobot.yaml` 的电机与姿态话题不同。改参数应改 Helm 配置，再重新生成。

| 项目 | 当前值与意义 |
|---|---|
| 姿态 | [DM-IMU](../../User/helm.yaml#L170)，USART2 只收设备预设的 1 kHz 数据组，云台订阅 `dmimu_euler` 和 `dmimu_gyro`。安装旋转配置为单位四元数，实物轴向还需验证 |
| Pitch | CAN3，GM6020，反馈 0x206，驱动 `reverse: true`，云台 `reverse_flag: true` 映射为 +1 |
| Yaw | CAN1，GM6020，反馈 0x209，驱动 `reverse: false` |
| 控制线程 | [ThreadFunc](../../Modules/FHU-RoboMaster/Gimbal/Gimbal.hpp#L253) 名义 1 ms，调用 Update → Control，在反馈检查通过后执行 ParseCMD。Control 内先做 PitchLimit，再由 Solve 计算输出 |
| 当前补偿 | `pit_lc`、`pit_theta`、`j_pit`、`j_yaw`、`yaw_k` 均为 0。现有 [Solve](../../Modules/FHU-RoboMaster/Gimbal/Gimbal.hpp#L644) 已有重力补偿公式 |
| 模式 | [事件绑定](../../User/helm.yaml#L348) 中左上为放松，左中为底盘跟随、云台常规，左下为小陀螺。辨识时底盘需静止，不能仅凭云台 COMMON 判断允许采数 |

### 启动和掉线

上电时保持左上档。Helm 从 USART2 接收从机 1 的 RS485 主动上报，串口为 2 Mbps、8N1。主控不请求停发、写入参数或重启传感器。保持角速度和欧拉角开启，在设备端增减加速度、四元数无需更改固件。驱动按组尾识别实际内容，只有本组收到的角速度和欧拉角会发布到相应 Topic。连续 4 组通过校验后开始发布，1000 Hz 下第一组到第四组相隔约 3 ms，设备开始发送前的耗时另计。

通过 RTT 执行 `dmimu status`。正常时应看到 `state=5`、`online=1` 和 `config_attempts=0`。查看最近一组的 `last_mask`，角速度和欧拉角为 `0x06`，加上加速度为 `0x07`，加上四元数为 `0x0E`，四项全开为 `0x0F`。两次查询间 `gyro` 与 `euler` 应同步增长。`first_stream_ms` 是首次上报通过验证时的主控运行毫秒数。

调试器可同时观察 `XRobotMain::gimbal.feedback_guard_.imu_state_` 与 `fault_`。首次就绪前为 `WAITING`，云台保持放松。若提前发出控制请求且未撤销，首次就绪时会从当前姿态开始控制。切回上档或失联会取消该请求。底盘模式仍由独立的遥控事件控制。

两路数据新鲜且数值有效时为 `READY`。曾经就绪后，数据过期或无效时为 `UNAVAILABLE`。运行中触发保护后，即使 IMU 已回到 `READY`，仍需切至上档清除故障，再重新选择控制模式。

### Yaw 双环调试

1. [预设](../../CMakePresets.json) 在 Debug 和 Release 中关闭 `GIMBAL_YAW_OMEGA_TEST`。[XR-DAP](../../.vscode/xrdap.ps1#L25) 使用 Debug 构建。独立的 `build/YawTest` 仍用于单速度环测试，启用该宏会绕过角度环。
2. [Helm 初始参数](../../User/helm.yaml#L210) 采用 Yaw 角度外环 P=5，输出限幅 ±1 rad/s，速度内环 P=0.32、I=0.22、积分限幅 0.60。手动模式下摇杆输入会累加到目标角，回中后保持目标角。先用小角度验证两个方向，再检查回摆和停稳误差。自瞄模式的目标角速度前馈在外环限幅后叠加。
3. 双环模式用 `target_yaw_cmd_.value_`、`pid_yaw_angle_.last_err_`、`last_yaw_omega_`、`pid_yaw_omega_.last_fb_`、`pid_yaw_omega_.i_` 和 `feedback_guard_.fault_` 观察响应。角度环传入的是最短角差，`pid_yaw_angle_.last_fb_` 固定为零。双环固件中没有 `yaw_test_omega_`。

如果要单独建一个关闭测试宏的构建目录，可在工程根目录运行下列命令。第一条会重新生成入口，最后一条只编译。单独构建不会改变现有 VS Code 调试任务所用的 ELF。

```powershell
xrobot gen -c User/helm.yaml
cmake --preset Debug -B build/Ident -DGIMBAL_YAW_OMEGA_TEST=OFF
cmake --build build/Ident
```

### 先分清力矩请求、驱动输出和估算力矩

[驱动](../../Modules/FHU-RoboMaster/RMMotorAncient/RMMotorAncient.hpp#L448) 把 `MODE_TORQUE` 请求变换为电压比例。按当前减速比默认值 1，忽略量化、过温保护和方向翻转，换算如下。

```text
比例 = clamp(请求值 / (0.741 × 3.0), -1, +1)
GM6020 电压指令 ≈ 比例 × 30000
```

所以 2.223 是当前驱动输入达到满比例的数值，不能据此确定电机实际能输出多少 N·m。Pitch 速度环输出限幅 2.5 已超过这个数值，叠加前馈后还可能更早饱和。只查看 PID 输出会漏掉驱动裁剪。

- **希望得到物理惯量**时，同时记录控制请求和电流反馈。驱动的 [Decode](../../Modules/FHU-RoboMaster/RMMotorAncient/RMMotorAncient.hpp#L355) 用 `raw_current × 0.741 × 3 / 16384` 估算力矩。先核实反馈比例、方向、时延与机械传动，再将对齐后的估算力矩作为拟合输入。Pitch 的 `reverse` 翻转了位置、速度和输出，反馈力矩计算没有同步翻转，不能原样假定同号。
- **只想改善现有 PID 下的重力前馈**时，可先用未饱和、实际发出的等效请求拟合慢扫，得到同一驱动和工况下的经验补偿。要明确记录单位。电压驱动下，动态参数会混入电机电气特性，不能直接解释为物理惯量。
- 物理力矩模型上线前还需要验证“期望力矩 → 实际力矩”的执行环节，例如经验证的电流闭环或标定过的映射。即使物理辨识很准，直接把数值写进电压比例接口也可能补偿错误。

### 1 kHz 计算不代表 1 kHz 发 CAN

Pitch 和两只摩擦轮共用 CAN3 的 0x1FF。[Pitch 的配置](../../User/helm.yaml#L115) 将 `group_trigger_timeout_ms` 设为 6。每次 Pitch 写入时，[驱动](../../Modules/FHU-RoboMaster/RMMotorAncient/RMMotorAncient.hpp#L407) 发送整帧。[摩擦轮线程](../../Modules/FHU-RoboMaster/InfantryLauncher/InfantryLauncher.hpp#L363) 每轮 Sleep(2)，两个槽位分别更新缓存。触发时，缓存已满 6 ms 的槽位清零。Pitch 停止写入时整组停发。实机辨识时应记录实际发帧时间和最后生效的指令。

## 3. 怎样把采数接进 Gimbal

模块内已有独立的 `GimbalMbc.hpp`，支持分轴控制。采数时只需再接入参考包的 `ident_generator.hpp`，请保留模块内的控制器版本。

**下列为接入逻辑示意**，其中许可判断、状态切换与日志队列需要在工程里实现。建议让云台线程独占辨识状态，外部只发一次启动或取消请求。

```text
Update() 刷新反馈和实测 dt
每拍优先检查 RELAX、遥控在线、反馈新鲜度、限位、异常周期和超时
    退出或异常 → Reset，active=0，按原有保护逻辑放松，禁止自动重启
正常模式 → ParseCMD()
辨识模式 → 跳过 ParseCMD，四个目标速度与加速度前馈清零
    首拍用实测姿态初始化目标，在起点稳定后只调用一次 Start...
    active = StepIdent(ident, dt_, pit_ref, yaw_ref_unwrapped)
    把两个目标赋给 target_pit_cmd_ 和 target_yaw_cmd_
    完成时结束该段，保持或平滑交还目标，不再继续写旧轨迹
Control() 保留 PitchLimit、串级 PID、电机状态判断及保护
采样入队，另一个任务负责传输
```

- `target_yaw_cmd_` 是 `LibXR::CycleValue<float>`，[StepIdent](../reference/gimbal-mbc-ident-pack/ident_generator.hpp#L99) 需要 `float&`。独立保存连续的 `float yaw_ref_unwrapped`，每拍再赋给周期角。直接把回绕角用于换向判断会在跨 ±π 时出错。Pitch 慢扫也需要持久目标，不能每拍重置为实测角。
- MBC 路径在 RELAX 时跳过解算。接入采数时也要避免放松时推进轨迹或采入有效数据。切回正常模式时从当前姿态接管，清理旧目标导数和积分。
- 新增启动条件时明确要求底盘静止、操作员主动授权，保留上档与失联退出。检查陀螺仪和电机反馈时间，单看 `feedback.state == 1` 无法排除陈旧数据。先在无运动输出条件下测试退出路径。

## 4. 怎么选三组动作

包按 FLU 坐标约定，抬头为负，低头为正。先在失能且机构有支撑时核对实测 Pitch 的变化方向、`gyro_data_.y()` 方向和电机角变化。确认 IMU 随 Pitch 架运动。参考包的 `pit_lo/hi` 用欧拉角，现有 `pit_min/max_angle` 用电机绝对角。

按当前配置减零点可得关节相对范围 `[1.658233 − 1.9558252, 2.2580197 − 1.9558252] ≈ [−0.2976, +0.3022] rad`。只有底盘水平、零点一致、方向正确时才近似等于欧拉角范围。应依据 [PitchLimit](../../Modules/FHU-RoboMaster/Gimbal/Gimbal.hpp#L607) 和实机反馈确定更小的范围。README 的负端 −0.30 rad 在上述近似下已经越界。预留机械余量，并为跟踪超调留空间。

| 顺序 | 调用及采集文件 | 要观察的特征 |
|---|---|---|
| 1 | `StartPitchSweep(speed, cycles, lo, hi)` → `ident_pitch_sweep.csv` | 固定 Yaw，Pitch 低速正反走过相同角度。近似匀速时两方向输入的平均值体现重力，差值体现摩擦。脚本同时回归这两部分 |
| 2 | `StartPitchSine(center, freq, amp, cycles, lo, hi)` → `ident_pitch_sine.csv` | 固定 Yaw，分次改变频率。扣掉重力后用角加速度拟合惯量，用角速度拟合摩擦。保证中心加减幅值都在有效范围内 |
| 3 | `StartYawTrap(pit, speed, accel, cycles, yaw_now, half_amp)` → `ident_yaw_trap.csv` | 先稳定 Pitch，再往复 Yaw。至少三个有区分度的 Pitch 角，最好留额外角度验证。每次启动前显式设置 `ident.pit_lo/hi`，此函数沿用已有边界 |

每次启动只跑一组。换频、移动到新中心和等待稳定期间保留 `active=0` 的行。**Yaw 的 half_amp 只是开始反向加速的位置。** 以 README 示例、1 ms 周期在电脑上运行原始生成器，输入 0.8 rad、2 rad/s、10 rad/s²，目标范围实测约 ±1.0 rad，最后停在 −0.801 rad。多出的 0.2 rad 对应减速距离 `v²/(2a)`。机构还可能继续超调，不能以 half_amp 充当硬限位。

## 5. 日志与离线拟合

建议先保存原始记录，包括请求、发送值、反馈、目标、状态、时间和序号，在电脑上对齐后再导出脚本需要的 CSV。三个文件的表头相同。

```csv
t_us,active,pit,yaw,gyro_pit,gyro_yaw,u_pit,u_yaw
```

| 列 | 在项目里怎么取 |
|---|---|
| `t_us` | 推荐以新陀螺样本的 `gyro_timestamp_us_` 为时间轴，单位 µs，段内严格递增。控制和 CAN 发送时刻另记。避免用同一帧反馈重复填多行 |
| `active` | 有效激励且数据可用记 1，准备、停顿、丢帧断点、保护、饱和等记 0。连续异常应中止试验 |
| `pit,yaw` | `euler_.Pitch()`、`euler_.Yaw()`，单位 rad，使用实测值 |
| `gyro_pit` | 在轴向正确、横滚可忽略的前提下取 `gyro_data_.y()`，rad/s |
| `gyro_yaw` | 建议原始日志保留 `gyro_data_.z()`。按本包假设，导给未改动的 Python 脚本时使用 `gyro_z / max(cos(pit), 0.2)`，rad/s |
| `u_pit,u_yaw` | 物理辨识用方向校正、时间对齐并验证过的估算力矩，N·m。做经验补偿时才用等效控制请求，单独标明单位 |

Yaw 的区别来自代码。[Python](../reference/gimbal-mbc-ident-pack/fit_gimbal_mbc.py#L50) 直接对 CSV 里的速率滤波求导，[MBC](../reference/gimbal-mbc-ident-pack/GimbalMbc.hpp#L284) 内部已做一次投影换算。因此在线 `Reset()` 和 `Step()` 传机体 Z 轴原始角速度，避免重复换算。可用展开后的 Yaw 角变化与角速度积分对照验证。若 IMU 安装不同或横滚明显，先重新核对坐标变换。

现有 [RTT0](../../User/app_main.cpp#L218) 与终端共用，缓冲区满会丢数据。不要在 1 ms 控制线程里逐行打印浮点 CSV。推荐采样入环形缓冲区，按二进制批量发送，电脑端用序号检查丢包。脚本按 `active > 0.5` 的连续行切段，至少 40 个样本，丢失时间不会自动切段。每段分别做零相位低通、求导并裁边，重力、Pitch、Yaw 默认截止频率分别为 15、30、25 Hz。

### 只做第一步

将 `ident_pitch_sweep.csv` 放入参考包目录。在该目录执行下列命令。当前电脑已能导入 NumPy 和 SciPy，其他环境缺包时用 `python -m pip install numpy scipy`。

```powershell
Set-Location E:\RM\xr\helm\SysID\reference\gimbal-mbc-ident-pack
python -c "from fit_gimbal_mbc import fit_pitch_gravity as fit; print(fit('ident_pitch_sweep.csv', 0.15))"
```

依次返回 `pit_lc`、`pit_theta` 和拟合分数。公式是 `−pit_lc × sin(pit + pit_theta)`。如果用的是与目前驱动一致的经验请求，可以先在留出的另一组慢扫数据上检查方向和误差，再把通过验证的两项填到 [helm.yaml](../../User/helm.yaml#L209)。如果得到的是物理 N·m，先完成执行器换算。保留原 PID，对比相同姿态下的稳态误差、速度环积分贡献和饱和次数。不要在原有重力项之外再加一次。

### 三组数据齐全后

```powershell
python .\fit_gimbal_mbc.py --sweep ident_pitch_sweep.csv --sine ident_pitch_sine.csv --trap ident_yaw_trap.csv
```

| 输出 | 含义 |
|---|---|
| `pit_lc, pit_theta` | 重力补偿的幅值和相位。相位与质心位置及角度零点有关，不要写到 `pit_zero` |
| `j_pit` | Pitch 转动惯量。相同角加速度下，惯量越大，所需力矩越大 |
| `j_yaw0, j_yaw_c2, j_yaw_s2` | Yaw 惯量随俯仰角变化，模型为 `J(p)=j_yaw0+j_yaw_c2·cos(2p)+j_yaw_s2·sin(2p)`。零俯仰时是前两项之和 |
| `pit_b, yaw_b` | 黏性摩擦系数，描述与速度成正比的阻力 |
| `pit_tc, yaw_tc` | 库仑摩擦幅值。用 `tc·tanh(w/fric_eps)` 平滑过零换向 |
| `fric_eps` | 命令行指定的平滑尺度，默认 0.15 rad/s，并非拟合结果 |

脚本的 R² 用残差方差计算，常量偏差可能被忽略。负摩擦会被截为 0，显示的分数用的是截断前的系数。应留一组未参与拟合的数据，比较预测输入与实测输入的均值差、均方根误差和换向残差。若结果对单次动作十分敏感，先排查符号、延迟、角度覆盖和饱和。不要为了通过检查强行改正负号。

## 6. 切换 Helm 的控制器

修改 [User/helm.yaml 的 mbc](../../User/helm.yaml#L225) 中的两个布尔值，再生成、编译并更新固件。开关在构造时读取，不支持运行中靠遥控器切换。表格假设 MBC 参数有效且关闭了 Yaw 速度测试宏。

| enable_pit | enable_yaw | Pitch | Yaw |
|---|---|---|---|
| false | false | PID | PID |
| true | false | MBC | PID |
| false | true | PID | MBC |
| true | true | MBC | MBC |

- 参考了 `sentry_gimbal.yaml` 的字段顺序、增益和 `TurtleHead` 的分轴选择方式。参考车 Pitch 使用达妙电机。Helm 的重力、惯量和摩擦参数都保留为零，MBC 两轴请求限幅先设为 2.2，未经过实机标定。
- 默认 `coupling=false`、`pit_yaw_acc=0` 时，单开 Pitch 只需标定该轴，`mbc.j_pit` 必须大于零。单开 Yaw 要求 `mbc.j_yaw0 > hypot(mbc.j_yaw_c2, mbc.j_yaw_s2)`。Pitch 打开耦合或交叉加速度补偿时也会用到 Yaw 惯量。核实驱动的实际力矩响应后再启用。
- 顶层 `j_pit/j_yaw/yaw_k` 仅供原 PID 路径，`mbc` 下的惯量独立使用。两种 Pitch 控制器共用顶层 `pit_lc/pit_theta`，每拍只加一次。启用 MBC 的轴跳过该轴的 PID 计算，未启用的轴保留原有输出。混合模式下若启用 `pit_yaw_acc`，用选中的 Yaw 请求估计加速度。
- [ConfigureMbc](../../Modules/FHU-RoboMaster/Gimbal/Gimbal.hpp#L539) 会在启动时检查参数。如果请求的配置无效，本次启动关闭两轴 MBC 并调用错误日志。调试器中可检查 `mbc_.param_.enable_pit` 和 `mbc_.param_.enable_yaw` 确认最终状态。`GIMBAL_YAW_OMEGA_TEST=ON` 时 Yaw 固定走原速度测试，Pitch 仍可独立启用。
- [Control](../../Modules/FHU-RoboMaster/Gimbal/Gimbal.hpp#L398) 在解析指令前检查反馈，PID、Yaw 阶跃测试和 MBC 都受保护。陀螺仪或欧拉角尚未到达、超过 50 ms 未更新、控制周期无效、电机 Update 报错、控制所用反馈或输出非有限时，两轴放松，清空 PID 和测试指令。回填给 `Applied()` 的是控制器最终请求，无法据此确认实际力矩。
- [GimbalGuard](../../Modules/FHU-RoboMaster/Gimbal/GimbalGuard.hpp) 还会检查陀螺仪冻结。Yaw 电机测速绝对值持续至少 0.5 rad/s，且陀螺仪 Z 轴读数连续 50 ms 完全不变时触发。电机相对底盘的速度和陀螺仪惯性角速度可能不同，单纯速度差不会触发。阈值需在实机上验证。
- 保护触发后先读取 `XRobotMain::gimbal.feedback_guard_.fault_`，随后把左拨杆切至上档（RELAX）清除锁存。确认 IMU 数据更新正常后再切回中档，测试模式需重新给定阶跃。故障码 0 正常，1 角速度或欧拉角缺失或超时，2 反馈或周期无效，3 陀螺仪冻结，4 输出非有限。
- Yaw 速度 PID 在目标绝对值不超过 0.01 rad/s 时每拍清除积分，保留比例制动和反馈历史。目标直接反向时先清积分再计算。该逻辑对正常 PID 和速度阶跃测试均生效。

从 Helm 根目录生成常规固件。此例显式关闭 Yaw 速度测试，保留现有 Debug 缓存。

```powershell
xrobot gen -c User/helm.yaml
cmake --preset Release -DGIMBAL_YAW_OMEGA_TEST=OFF
cmake --build --preset Release
```

## 7. 模块版本与测试

[云台模块](https://github.com/FHU-RoboMaster/Gimbal) 检出到 `Modules/FHU-RoboMaster/Gimbal`。DMimu `9bb2e5a` 已包含只收模式，Gimbal 自 `5e5cdbc` 起包含启动保护和回放测试。当前版本以 [xrobot.lock](../../xrobot.lock) 为准。

[反馈保护与积分测试](../tests/gimbal/gimbal_guard_test.cpp) 使用 LibXR 的实际 PID 实现。以下命令在 Helm 根目录运行，要求支持 C++20 的编译器。

```sh
g++ -std=c++20 -Wall -Wextra -Werror -DLIBXR_DEFAULT_SCALAR=float -IMiddlewares/Third_Party/LibXR/src/core -IMiddlewares/Third_Party/LibXR/src/utils -I. SysID/tests/gimbal/gimbal_guard_test.cpp -o build/gimbal_guard_test
./build/gimbal_guard_test
```

[桌面单元测试](../tests/gimbal/gimbal_mbc_test.cpp) 覆盖四种开关、惯量检查、限幅、ESO 复位和混合模式的交叉补偿。

```powershell
g++ -std=c++17 -Wall -Wextra -Werror -I. SysID/tests/gimbal/gimbal_mbc_test.cpp -o build/gimbal_mbc_test.exe
& ./build/gimbal_mbc_test.exe
```

已完成桌面模拟和 Debug、Release 编译。尚未烧录、采集实机 CSV 或验证电机和 IMU 的实际方向、时延与力矩比例。
