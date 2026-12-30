# 双轴云台配置与验证

| 产品配置 | 控制模块 | 默认控制 |
| --- | --- | --- |
| [helm.yaml](../../User/helm.yaml) | FHU-RoboMaster/Gimbal | 双轴串级 PID，使用 DM-IMU |
| [xrobot.yaml](../../User/xrobot.yaml) | FHU-RoboMaster/Gimbal | 双轴串级 PID，使用板载 IMU |
| [helm_auto.yaml](../../User/helm_auto.yaml) | xiaoshuaijie/AutoGimbal | 双轴串级 PID，可按轴启用 MBC + ESO |
| [sentry.yaml](../../User/sentry.yaml) | FHU-RoboMaster/SynergeticGimbal | 三轴独立配置 |

每次只生成一份产品配置。以高级版为例，在工程根目录执行以下命令。

```powershell
xrobot gen -c User/helm_auto.yaml
cmake --preset Debug
cmake --build --preset Debug
```

切回基础版时把生成命令的路径改成 `User/helm.yaml`，再编译。固件入口以生成的 `User/xrobot_main.hpp` 第一行为准。构建不会自动烧录。

## 选择控制器

在 `helm_auto.yaml` 中找到 `id: gimbal` 的 `param.mbc`。俯仰和偏航分别由 `enable_pit`、`enable_yaw` 决定。每个轴的 `false` 选串级 PID，`true` 选 MBC + ESO。修改后需要重新生成、编译和烧录。运行时的工作模式事件只改变工作状态与命令解析。

当前模型惯量 `mbc.j_pit` 和 `mbc.j_yaw0` 都为零。启用前须使用实测模型并通过 [AutoGimbalMbc::Valid](../../Modules/xiaoshuaijie/AutoGimbal/AutoGimbalMbc.hpp) 检查。启用俯仰要求正俯仰惯量，启用偏航或需要偏航模型的耦合补偿要求 `j_yaw0 > hypot(j_yaw_c2, j_yaw_s2)`。若请求的模型无效，构造时记录错误并回退到双 PID。外层 `param.j_pit`、`param.j_yaw` 用于 PID 惯量前馈。

`GIMBAL_YAW_OMEGA_TEST` 默认为关闭。开启时只对使用 PID 的偏航轴生效，在在线手动常规模式下允许独立速度环测试。该开关不更改 MBC 选型。

## 欧拉角速度反馈

`Gimbal` 和 `AutoGimbal` 各自在 `Solve()` 中调用一次 `ComputeEulerRates()`，根据 ZYX 姿态和机体角速度计算反馈。角度单位为 rad，角速度单位为 rad/s。

```text
pitch_rate = gyro_y * cos(roll) - gyro_z * sin(roll)
yaw_rate   = (gyro_y * sin(roll) + gyro_z * cos(roll)) / max(cos(pitch), 0.2)
```

偏航分母下限用于限制接近俯仰 ±90° 时的噪声放大。PID 和 MBC 共用上述反馈。`AutoGimbalMbc::Reset(pit_rate, yaw_rate)` 和 `Step()` 直接接收欧拉角速度。`Step()` 仍需要俯仰角来计算偏航惯量和耦合项。陀螺仪冻结检测继续检查原始 Z 轴读数。

## 力矩下发

普通 `Gimbal` 使用 LibXR 的 `PID::Calculate()` 做抗积分饱和。俯仰和偏航分别使用 `pid_pit_omega.out_limit` 和 `pid_yaw_omega.out_limit`（当前 YAML 位置参数中的第六项）。该限值只约束速度环 PID 项。每拍先清除上拍的前馈，再计算 PID，然后用 `SetFeedForward()` 保存本拍惯量前馈与俯仰重力补偿或偏航阻尼。最终请求为 PID 输出加上 `GetFeedForward()`，可以超过 PID 限值。

`helm.yaml` 保留俯仰 2.5、偏航 2.4 的速度环限幅。GM6020 驱动的力矩请求上限为 2.223 N·m，驱动可能先于 PID 饱和。PID 无法感知驱动的额外限幅或过温停机。`AutoGimbal` 仍保留驱动阈值积分回滚和 `ComputeEffectiveTorque()`，并将结果反馈给启用的 ESO。

## 外部轨迹和采集

外部工具负责产生轨迹、采集反馈和离线拟合。使用双轴 PID 跟踪时，需通过已有 CMD 路径进入非手动控制，并保持 `GetAIGimbalStatus()` 有效。`gimbal_cmd` 提供两轴绝对角、角速度与角加速度，单位依次为 rad、rad/s、rad/s²。普通手动工作模式仍按增量处理。选择 PID 不会启动采样。

`gimbal_cmd` 是板内话题。电脑连接与采集桥接需另外提供。两个电机相对角话题不能单独用于拟合。[离线脚本](../reference/gimbal-mbc-ident-pack/fit_gimbal_mbc.py) 的 CSV 字段如下。

```text
t_us,active,pit,yaw,gyro_pit,gyro_yaw,u_pit,u_yaw
```

记录同步时间戳、激励标记、两轴实际姿态、对应的角速度以及限幅后的下发力矩，并核对单位和方向。拟合脚本直接对输入速率求导，`gyro_pit` 和 `gyro_yaw` 应分别填入上面的 `pitch_rate` 和 `yaw_rate`。如果采集的是机体系角速度，还需同步记录横滚角和俯仰角，离线换算一次。

旧 `gim` 命令、采样邮箱和 Ident 预设已移除。`SysID/tools/gimbal_tune/openocd_client.py` 不能直接读取新固件。旧协议与轨迹算法保留在 [legacy](../tools/gimbal_tune/legacy)，仅供离线回归。旧固件构建目录里的 ELF 文件不代表本次构建结果。

## 模块版本与测试

[xrobot.lock](../../xrobot.lock) 已锁定基础版 Gimbal `4c8ff23` 和高级版 AutoGimbal `42cd0dd`。在工程根目录运行 `xrobot setup --frozen` 可检出这些版本。

主机回归使用 C++20 和 Python，在工程根目录运行。

```sh
bash SysID/tests/run_gimbal_tests.sh
python -m unittest discover -s SysID/tests/gimbal_tune
```

主机测试用模拟反馈和电机检查轨迹跟踪、故障锁存、放松抢占、积分回滚和控制器选择。实际 IMU 安装方向、电机力矩比例、时延与机械限位仍需在硬件上验证。
