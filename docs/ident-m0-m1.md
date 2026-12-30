# AutoGimbal × SysID V3.1 阶段汇总与后续计划

2026-12-30，按 [V3.1 计划](plans/plan_v3.1.md) 的 T01–T12 继续执行。三套 Debug 固件已链接，主机已完成故障注入、显式清错、二次授权和满容量复算。M0 仍缺历史原始采样，M1 仍缺台架与外部 CAN 验收。**M2 禁止带载启动。** 本轮没有连接探针、刷写或操作电机。

## 目录归属

所有辨识工具与主机测试均以 Helm 里的 [SysID 子模块](../README.md) 为准。DR16 回放、SIZ0 工具、历史调参分别位于 [tools/dr16_sim](../tools/dr16_sim/README.md)、[tools/ident](../tools/ident) 和 [tools/gimbal_tune](../tools/gimbal_tune)。原 Helm 根目录下的全部测试已归入 [SysID/tests](../tests/README.md)。普通配置、已有驱动及 LibXR 仍由 Helm 提供。

辨识专用的 YAML、总线声明、板端入口、交接端口和两份接入补丁集中在 [ports/helm](../ports/helm)。只有 ident 构建会在隔离 BSP 内复制这些文件并应用补丁。构建从子模块本地克隆独立的 Git 目录，再写入工作区快照，避免构建副本指向 Helm 的 Git 索引。普通 Helm 和独立 QDU 构建均不接入零输出线程。

## 板端资源

下表为本次链接结果，单位 B。DTCM 容量 131,072，RAM_D1 容量 327,680，Flash 容量 1,048,576。三版 RAM_D2 均为 0 / 32,768，RAM_D3 为 64 / 16,384，ITCM 为 0 / 65,536。

| 隔离配置 | DTCM 已用 | DTCM 余量 | D1 已用 | D1 余量 | Flash 已用 |
| --- | ---: | ---: | ---: | ---: | ---: |
| layout-normal · helm_auto | 126936 | 4136 | 4456 | 323224 | 250424 |
| layout-qdu · small_yaw | 2816 | 128256 | 193640 | 134040 | 181148 |
| layout-zero · helm_auto_ident | 120504 | 10568 | 270496 | 57184 | 205280 |

独立 QDU 示例仅用于编译回归，在 BSP 副本中适配外设并将整个零初始化区移到 D1，保留原生抓包。该行不能直接和 Helm 的 DTCM 用量比较。根目录 Sentry 入口和原有链接脚本保持原样。

### M1 已分配与 M2–M5 预留建议

- M1 唯一采集区 g_sysid_frames 位于 0x240020a0，32 B 对齐，大小 262144 B。128 B 每帧，容量 2048 帧，按 2 ms 记录可覆盖约 4.096 s，首末时间差 4.094 s。元数据另置。记录按帧清缓存，CRC 随帧更新。长窗口要先核算抽帧或分段。
- 任务监测的 D1 增量为 3872 B。0x24001180 起 2304 B 为任务枚举临时区，0x24001a80 起 1568 B 为 g_sysid_tasks。仅在双轴停止且所有权已归还后遍历一次任务，先写回数据再写回头部。主机核对启动代次、会话、任务数和 CRC。最多 64 个任务，计数为零或报告缺失时视为证据不足。模拟器不伪造 FreeRTOS 水位。
- 控制块 g_sysid_mailbox 位于 0x2001bf80，大小 352 B。会话对象为 664 B。ucHeap 为 100352 B，已经计入 DTCM。SysID 栈申请 3072 B，32 个可用槽的队列按 33 × 24 B 估算，加 96 B 任务控制块约 3960 B，未含分配头、订阅和回调。建议启动前在现有堆内留 8192 B 连续空间。当前固件仅检查创建任务前最大块至少 4096 B，不能据此认定 8192 B 目标或水位达标。
- 下表仅给出后续设计应尽量控制的增量上限，按各对象并存保守累加。后续尚无类型实测值。以 M1 的辨识配置为基线，不向普通 Helm 的剩余 4136 B 中添加这些对象。

| 首次引入 | DTCM 静态增量预算 B | 扣除后余量 B | 共用与复核 |
| --- | ---: | ---: | --- |
| M2 三段状态和临时模型 | 1024 | 9544 | 复用 256 KiB，补核独立保持器栈和完整行程时长 |
| M3 轨迹参数及求值 | 1024 | 8520 | 互斥复用采集区，重算帧宽和采样周期 |
| M4 双轴绑定及同步 | 2048 | 6472 | 两轴状态同时计入，订阅和总线观测另测堆 |
| M5 参数、事务与回滚 | 2048 | 4424 | 按实际副本、对齐及回读结构核算 |

上述预算计入 D1 当前工作区、任务快照和外围缓冲。其余 57184 B 保持空闲，后续新缓冲不得预先按零成本放行。动态堆增量、Flash 增量和时序逐阶段复测。不缩减已有堆。各阶段超预算时先重新评估。

## 实施与证据

- T01–T02 已保存输入和构建日志。普通 Helm 使用 FHU，独立示例使用 QDU，集成版使用 FHU 和通用会话。XRobot 只在构建副本固定修改后的模块快照。原工作区有未提交改动。DMimu 发布 dmimu_gyro、dmimu_euler，辨识控制线程订阅两者。普通 Helm 底盘依靠 yawmotor_angle，未为 chassis_euler 新增传感器。
- T03 已复核 SysID/examples/results/2026-11-17 两份历史拟合报告和元数据。归档说明未含原始文件。合成 GIMT v2、SysID 原生格式、错轴、未知单位、错误 CRC、截断及序号缺口分别验证。没有从历史原始字节重新拟合实机结果。
- T04–T09 已实现独立零输出控制路径、按轴交接、DR16 新边沿、双轴停止、心跳、时间戳保护和冻结读回。真实 FHU 两驱动使用模拟 CAN 完成编码、入队错误、特殊帧、共享组等测试。实机版本只绑定 GM6020。零输出阶段记录实测接管目标，不提供带载保持能力。
- T10–T11 Python CLI 具备仿真、只读状态、指定抓包读回、离线复算和零输出入口。模拟采用相同 C++ 会话和协议，运行时无需探针。固件与模拟均不做物理辨识。补测仅模拟，三段物理拟合和受限前馈属 M2。
- T12 带一次补测的主机演练 CLOSED，借还各一次，双轴停止掩码 3，非零输出计数 0。四份记录各 2048 帧，共 8192 帧。每份 64 个 4 KiB 分块，全部校验、释放并通过逐段和整轮离线复核。本轮模拟确认最长 2.96 ms，读回耗时 16.52–18.79 ms，主机心跳最大间隔 57.15 ms，模拟 MCU 时钟最大间隔 88 ms。模拟时钟按轮询推进，这些数值不能用于确定实机阈值。
- 24 项协议测试涵盖错服务、模拟拒连、目标暂停、UID 或 ELF 不符、旧版本、半写、未确认提交、确认丢失和错配、旧记录、短块、断连、坏 CRC、复位代次变化、只读重连、Ctrl+C、故障残段及二次授权。Tcl 测试用内存套接字驱动实际 Python 客户端与 C++ 模拟会话。C++ 另测读回超时、撤权与补测同拍、归还时急停、控制周期抖动和漏拍。DR16 离线回放 35 项通过，SysID、双驱动、云台和 Synergetic 回归通过。旧工具 41 项中 40 项通过，缺旧 Ident ELF 的 ABI 比对跳过。新版 ELF 的 141 项布局核对已通过。

本机证据在 Helm 的 `build/ident/`。表中三个构建目录各自保留 inputs、src、commands.log、sha256.json 和 src/build/Debug 的 ELF、MAP。迁移后的零输出版构建号为 `1297537521`，ELF 摘要见同目录的 CtrBoard-H7_ALL.ident.json。三套 ELF、MAP 已与清单逐一核对。此前的 `zero-recovery` 构建号为 `3156367171`，历史证据保留在 `m1-recovery/`。

迁移验证记录在 `build/ident/layout-migration/`。其中 `abi.json` 为新版 ELF 检查，`full.json` 和 `full-audit.json` 为满容量模拟与整轮复核，`dr16-final.json` 为拨杆回放，`fixtures-final/report.json` 为回放样例。另见 `unittest.log`、`standalone.log`、`ident-wsl.log`、`gimbal-wsl.log`、`synergetic-wsl.log`。build 受 Git 忽略，清理前另存证据。SysID 是 Git 子模块，交付时须同时保存子模块变更与 Helm 记录的子模块版本。

## SIZ0 v2 与会话恢复

本次新增显式清错和任务快照，在线版本升到 SIZ0 v2。旧 SIZ0 v1 与 GIMT v2 均不能用此 CLI 在线接管。协议采用小端，沿用 352 B 控制块，不能按旧 ELF 的地址读写。板端帧时间为微秒时钟低 32 位，差值按无符号回绕计算。

| 字节偏移 | 写入者 | 约定 |
| --- | --- | --- |
| 0–63 | MCU | 身份、构建、启动代次、三字 UID、能力、帧区与布局。Helm 的能力值为 3，末字为任务快照地址。 |
| 64–111 | 主机 | 先写 40 B 内容与 4 B CRC，读回核对，再单独提交 4 B 序号。CRC32 覆盖前 40 B 拼接序号。一个启动代次内命令号递增，不跨零回绕。 |
| 112–123 | 主机 | 会话号与心跳计数占 8 B，持续停止请求单独占 4 B。124–127 保留。 |
| 128–351 | MCU | 状态首尾版本必须相同且为非零偶数，主机复读首字和身份。确认匹配原会话、操作、段、尝试、抓包号、CRC 和序号。 |

1. 连接或身份不明时停止写入，包括心跳和停止字。板端依靠心跳失效退出。主机不重放未确认的提交。链路仍可信时，Ctrl+C 或本地 CRC 校验失败会请求停止并核对双轴归属。中断分块保留为 `.partial`，未校验记录不释放。
2. 重连先用 `status` 核对，必要时用 `dump-sysid --boot B --session S --number N` 只读导出。两者均不发心跳、不释放。命令中的 B、S、N 是状态返回的十进制值，设备命令还需显式指定匹配的 `--elf` 与 `--uid`。
3. 只有人工确认本轮结束后才单独执行 `clear-session --boot B --session S`。须为 CLOSED 或 FAULT_LATCHED、双轴停机已确认、无借轴、无非零输出记录、DR16 双上回中。若有冻结记录，还需显式给出 `--release-number N`。CLI 先归档并校验，再单独释放、清错。故障残段只能归档为诊断数据。若释放成功而清错被拒，先只读核对实际状态。
4. 清错只回 IDLE，保留同一启动代次内的上次会话号和命令序号，不调用驱动清错或使能。下一轮须重新准备、更大会话号、对应心跳和新的左上切左中边沿。不会自动接续上轮。

## 下一步顺序

1. 取得 2026-11-17 的 yaw_actual_run1 和 yaw_actual_run3 原始采样、格式与单位说明后，按原版本独立复算。现有 fit.json 与 metadata.json 只能核对摘要。
2. 经台架确认后再测 M1。核对目标 UID、固件构建号、机械支撑、防坠、人员撤离、拨杆和急停。记录 resources.largest_start（启动订阅前）、largest_before（创建 SysID 任务前）、min_heap、各任务 min_stack_bytes、控制周期、最坏执行时间、漏拍和整段传输期间最长心跳间隔。外部 CAN 记录同时确认两轴实际零输出，其他机构无动作。任一未知或未通过都不进入 M2。
3. M1 关闭后单独完成 T13，标定安装、限位、零位和保护阈值，再验证无新模型的带载保持和交还。T13 通过后才可安排 T14–T16。

## 离线复现

在 Helm 根目录运行，需支持 C++17 和 C++20 的编译器、Python 3.11+ 和已初始化的 `SysID` 子模块。构建时另需 XRobot 1.0.1、CMake、Ninja、ARM GCC 和本机 QDU 示例模块。构建脚本要求输出子目录尚不存在。布局复核使用 ARM GDB 离线加载 Debug ELF。整轮复核传入 CLI 返回的 directory。

```text
python SysID/tools/ident/build.py normal check-normal
python SysID/tools/ident/build.py standalone check-qdu
python SysID/tools/ident/build.py ident check-zero -j 5
python SysID/tools/ident/check_elf.py build/ident/check-zero/src/build/Debug/CtrBoard-H7_ALL.elf
python SysID/tools/ident/replay_tests.py --output build/ident/check-fixtures
python SysID/sysid_cli.py identify --axis pitch --sim --sim-retry --frames 2048 --json
python SysID/tools/ident/audit_session.py "<directory>"
python SysID/tests/run_tests.py
python -m unittest discover -s SysID/tests -v
bash SysID/tests/run_ident_tests.sh
bash SysID/tests/run_gimbal_tests.sh
bash SysID/tests/run_synergetic_tests.sh
python SysID/tools/dr16_sim/run.py --report build/ident/dr16-new.json
```

Linux 主机回归在 WSL Ubuntu 24.04 下执行。Windows 默认 MinGW 缺少可加载的运行库，因此使用已配置的 `build/ident/hostbin/g++.cmd`。DR16 回放使用主机编译器的系统头文件搜索路径引入 CMD，保留模拟器源码的严格告警检查。未更改 CMD 或全局环境。
