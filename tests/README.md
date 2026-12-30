# 主机测试

从 Helm 根目录运行。编译和模拟只使用电脑上的数据。每个 Bash 入口都会根据脚本位置定位 Helm，输出写入 `build/host_tests`。

| 目录 | 从 Helm 根目录运行 | 覆盖范围 |
| --- | --- | --- |
| [standalone](standalone) | `python SysID/tests/run_tests.py` | 独立 SysID、采样、反馈、摩擦及惯量拟合，含 stubs 和原核心 reference |
| [ident](ident) | `bash SysID/tests/run_ident_tests.sh` | C++ 会话、模拟 CAN 上的真实驱动、Python 协议异常注入 |
| [gimbal](gimbal) | `bash SysID/tests/run_gimbal_tests.sh` | 普通与高级双轴控制器、保护、MBC、轨迹和遥测 |
| [synergetic](synergetic) | `bash SysID/tests/run_synergetic_tests.sh` | 双偏航互锁、控制时序、驱动反馈和通信故障 |
| [gimbal_tune](gimbal_tune) | `python -m unittest discover -s SysID/tests/gimbal_tune -v` | 历史 GIMT 数据、参数、诊断和调参工具 |

运行 `python -m unittest discover -s SysID/tests -v` 可合并执行 ident 与 gimbal_tune 的 Python 测试。单独克隆 SysID 时，在仓库根目录运行 `python -m unittest discover -s tests -v`。缺少外层 `User/helm_auto.yaml` 时，旧版调参测试读取 [辨识配置](../ports/helm/helm_auto_ident.yaml) 中的云台参数。该替代仅限测试。

独立版测试依赖临时生成的采样，单独由 `run_tests.py` 编排。旧 GIMT 的 ABI 测试需要旧 Ident ELF，没有该文件时会跳过。新版 SIZ0 的 ELF 由 [check_elf.py](../tools/ident/check_elf.py) 单独检查。

DR16 授权和手动停机回放见[模拟器说明](../tools/dr16_sim/README.md)。三套固件的隔离构建与整轮抓包复核见[阶段记录](../docs/ident-m0-m1.md)。
