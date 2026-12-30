# Helm 云台自动辨识与 DAPLink 自动调参 — 阶段交接与后续执行计划表

> **历史记录**　以下内容对应拆分前的固件。文中的部署流程、阈值和旧固件命令仅供追溯。当前配置与测试见[双轴云台使用说明](gimbal-controllers.md)和[M1 阶段记录](ident-m0-m1.md)。

> **更新时间**：2026-12-28
> **当前方案**　[V3.1 计划](plans/plan_v3.1.md)
> **当前板载固件**：**已无损还原至原板 1 MiB Flash 全片备份**（`Verified OK`、`Target state: running`；下次联调前需先合入 `GimbalIdent` 抬头修复并重烧 `build/Ident/CtrBoard-H7_ALL.elf`）
> **硬件探针**：USB 无线配对 `XR-DAP-S3`（序列号 `<探针序列号>`，支持 `-Tcp` 切 `.vscode/cmsis-dap-tcp.cfg`）
> **芯片 UID**：`<板卡UID>`
> **历史备份路径**　`build/backups/flash_<板卡UID>_20261227_222438_811.bin`。迁移核查时该路径没有备份文件，不能据此确认可回退。
> **原板备份 SHA256**：`82365E7AADCD335DEEA3B940952243A20DE973099BB2BD549B923E09B18B161E`

---

## 一、已完成基线总览（Stage 0 – Stage 3 已验收）

| 阶段 | 状态 | 关键交付物 | 验证证据等级 |
|---|---|---|---|
| **Stage 0** | ✅ 已完成 | `CMakeLists.txt` / `CMakePresets.json`（`Ident` 预设与 `GIMBAL_YAW_OMEGA_TEST` 互斥）、`SysID/tests/gimbal/gimbal_guard_test.cpp` 参数同步、`.vscode/xrdap-rtt.ps1` | **Level 2 / 6 / 7**：三套 ARM 编译通过、互斥生效、原板 1 MiB Flash 备份完成并记录 SHA256 |
| **Stage 1** | ✅ 已完成 | `GimbalKinematics.hpp`、`Gimbal.hpp`（P0 无锁单写者模式同步、Yaw 投影统一、`JFeedforward` 去重限幅、`2.223` 驱动限幅与抗积分饱和）、`GimbalMbc.hpp`（ESO `wo*dt < 1.2` 与 `z2` 护栏）、`SysID/tests/gimbal/gimbal_kinematics_test.cpp` | **Level 2 / 6 / 7**：上板零激励实测控制周期 `933–1082 us`（峰值 `1111 us`），DM-IMU 1 kHz 同步上报，CAN3 `0x1FF` RELAX 态无报错 |
| **Stage 2** | ✅ 已完成 | `GimbalTelemetry.hpp`（64 B 采样帧 + 增量 CRC32 + 256 KiB 录制器）、`GimbalTuneParam.hpp`（三槽位 + DTCM 事务邮箱）、`User/gimbal_tune_bridge.hpp`、`User/app_main.cpp` 用户区接入、`SysID/tools/gimbal_tune/{openocd_client,swd_mailbox,decode,capture,link_bench}.py` | **Level 2 / 6 / 7**：5 项 C++20 + 13 项 Python（DWARF 偏移对齐）全绿；上板 `link_bench` 一次通过（PING `17.75 ms`、心跳稳定、非法参数拒收、回滚一致、512 帧 SWD 导出 `162.7 KiB/s`、0 缺帧、CRC 通过、断连恢复通过） |
| **Stage 3** | ✅ 全部验收通过（含 3 项人工遥控急停） | `GimbalTrajectory.hpp`（6 类受限轨迹、连续展开角 + 保守提前制动、`>=0.05 rad` 防削顶）、`GimbalIdent.hpp`（9 态安全机、10+ 项瞬时中止/自动回滚、`dry_run` 零输出干跑）、Mailbox v2（`440 B`）、`User/helm.yaml` 仅增 `GIMBAL_IDENT_BINDINGS`、`SysID/tools/gimbal_tune/dry_run_check.py` | **Level 2 / 6 / 7**：7/7 C++20 + 21/21 Python 全绿；上板 `dry_run` 全部通过：双上档全周期、A1 摇杆介入急停（`STICK_INTERVENTION`，`1267` 帧 `max |u|=0`）、A2 拨杆切换急停（`SWITCH_CHANGED`，`1949` 帧 `max |u|=0`）、A3 遥控器关机急停（`RC_OFFLINE` 且重开保持锁存）、A4 显式清错、`HEARTBEAT_TIMEOUT`（USB 瞬断 `601` 帧 `max |u|=0` 且重连锁存） |
| **Stage 4** | ✅ 桌面软件与单测验收完成（41/41）<br>⏳ 待合入 `GimbalIdent` 抬头修复后上板跑 Step B | 已全部落盘主工作区：`align.py`、`fit_models.py`、`sim.py`、`metrics.py`、`autotune.py`、`report.py`、`cli.py`、`SysID/tests/gimbal_tune/test_stage4_ident_tune.py` | **Level 2**：主工作区结合 `Ident` ELF 跑通 **41/41（0 skipped）**；仿真辨识 `<5%` 相对误差（`R² > 0.9999`）、PID/MBC+ESO 寻优与异常回滚、YAML 往返与 8 个 CLI 子命令全部通过 |
| **Stage 5** | ⏳ 下次执行（已前置发现 Step B1a 抬头边界） | 实机自动辨识与自动调参闭环、四组同轨迹 A/B 对照、参数固化 `User/helm.yaml`、`Release` 固件复测、模块 commit 与 `patches/` 收口 | ⏳ 下次第一步先复核合入 `GimbalIdent.hpp` 的 `RELAX` 自然垂落抬头修复（派单 `helm-ident-relax-liftoff-01`），重编烧录 `Ident` 固件后直接执行 Step B1–B3 与 Step C/D |

### 当前关键实测数据记录（下次直接复用）
- **Ident 内存布局（Stage 3 ELF）**：
  - `g_gimbal_tune_mailbox`：`0x2001B364`（`440 B`，DTCMRAM，剩余 **`3,400 B`**）
  - `g_gimbal_capture_buf`：`0x24001180`（`262,144 B = 256 KiB`，`.axi_ram` 32 B 对齐，RAM_D1 剩余 **`61,056 B`**）
- **实测安全欧拉 Pitch 区间（已扣除 `0.05 rad` 裕度）**：`[-0.3378, +0.1620] rad`（有效安全行程约 `0.50 rad ≈ 28.6°`，中点约 `-0.088 rad`）
- **实测 `RELAX` 自然垂落位（Step B1a 发现）**：`resting_pit = -0.5773 rad`（`pit_enc = 1915`），低于软件下限（`-0.3878 rad`）约 `0.19 rad`、低于 `safe_pit_lo` 约 `0.24 rad`。原 Stage 3 固件在 `PRECHECK`/`MOVE_TO_START` 即严格检查 `[safe_pit_lo - 0.02, safe_pit_hi + 0.02]`，导致 `RELAX` 态首次启动闭环即触发 `SOFT_LIMIT`；需合入 `GimbalIdent.hpp` 抬头包络修复后再跑闭环。
- **上板重要实测注意事项**：
  - SWD 软复位（未断电重启 DM-IMU）后，DM-IMU 约需 **25–30 s** 恢复 1 kHz 主动双帧流，之后 `imu_age_us` 稳定在 `830–930 us`；发起激励前务必确认 `dry_run_check --mode status` 中 `guard=0` 且 `safe_pit_lo ≈ -0.338 rad`（未完成预热时 `safe_pit_lo` 会偏离）。
  - 无线 XR-DAP-S3 若 PC 端 USB 接口松动会报 `error submitting USB write: Input/Output Error`，目标板会安全锁存 `HEARTBEAT_TIMEOUT`，需重启 OpenOCD 并 `--clear-fault` 后继续；必要时可改用 `-Tcp` 模式。
  - Step C4 的 Yaw 多 Pitch `YAW_TRAP` 辨识建议将 3 个 Pitch 姿态拉宽至安全区两端附近（如 `-0.32 / -0.09 / +0.14 rad`），避免 `-0.25 / -0.09 / +0.08 rad` 因条件数超限回退常值 `j_yaw0`。

---

## 二、下次上机执行计划表（按序推进）

> **每次开始前先在一个终端常驻启动 OpenOCD（无 reset、无 halt）**：
> ```powershell
> powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\.vscode\xrdap-rtt.ps1 -Elf build/Ident/CtrBoard-H7_ALL.elf
> ```
> （如需 Wi-Fi TCP 模式，追加 `-Tcp`。）

### Step A：Stage 3 剩余 3 项人工物理急停演练（✅ 2026-12-28 已全部 Level 7 验收通过）
- A1 摇杆介入急停：`FAULT_LATCHED (STICK_INTERVENTION)`、`frames=1267`、`max |u|=0`、锁存不重启；
- A2 拨杆切换急停：`FAULT_LATCHED (SWITCH_CHANGED)`、`frames=1949`、`max |u|=0`、锁存不重启；
- A3 遥控器关机急停：`FAULT_LATCHED (RC_OFFLINE)`、重开遥控仍锁存不重启；
- A4 显式清错：`ident_state=DISARMED abort_reason=NONE rc_online=1`。

---

### Step B0：合入 `GimbalIdent` 抬头修复并重烧 `Ident` 固件（下次第一步，约 5 分钟）
1. 复核 Codex 派单 `helm-ident-relax-liftoff-01`对 `Modules/FHU-RoboMaster/Gimbal/GimbalIdent.hpp` 与 `SysID/tests/gimbal/gimbal_ident_test.cpp` 的改动（允许 `PRECHECK`/`MOVE_TO_START` 从 `RELAX` 自然垂落位 `-0.577 rad` 平滑抬头进入安全区，禁止向止位外继续越界，进入 `SETTLING..HOLD` 恢复严格软限位）；
2. 同步至主工作区，复跑全套 C++20 单测 + `cmake --build --preset Ident` + Python `41/41` 单测；
3. 烧录新 `build/Ident/CtrBoard-H7_ALL.elf`（`verify reset exit`），启动常驻 OpenOCD 并等待 30 s 确认 `guard=0`、`safe_pit_lo ≈ -0.338`。

---

### Step B：原参数 PID 小幅低速闭环基线采集（约 15 分钟，首次实机闭环运动）
**机械安全前检（必须逐项确认）**：
- [ ] 整车架稳 / 底盘可靠支撑，云台 Pitch/Yaw 运动范围内无任何线束拉扯或外物干涉；
- [ ] 遥控器保持**默认双上档（`SW_L=TOP, SW_R=TOP`）且摇杆回中**（底盘与发射机构始终 `RELAX`）；
- [ ] 一只手随时在遥控器上准备**拨动摇杆 / 切档 / 关机**任意急停；
- [ ] 已确认 Stage 4 的 Python 单测 `python -m unittest discover -s SysID/tests/gimbal_tune -v` 全绿。

| 序号 | 任务 | 执行动作 | 验收指标 |
|---|---|---|---|
| B1 | 小幅低速单轴试探 | 先用 `cli.py run-traj` 跑极小幅 `PITCH_STEP`（如 `amp=0.05 rad`）与 `YAW_STEP`（如 `amp=0.10 rad`） | 运动方向完全正确、无异常抖动、结束即刻自动退回 `RELAX` |
| B2 | 原参数 PID 基准采集（**Group 1**） | 运行 `python -m SysID.tools.gimbal_tune.cli baseline --output build/sessions/group1_baseline_pid` | 保存同轨迹 `PITCH_STEP` / `YAW_STEP` / `PITCH_SINE` / `YAW_SINE` 原始 `.npz`/`.csv` 与量化指标（RMS/P95/调节时间/超调/饱和占比/抖动） |
| B3 | **CAN3 `0x1FF` 摩擦轮干扰专项复核** | 检查 B1/B2 录制帧中 `u_pit_eff`、`pit_fb_torque`、`pit_omega_motor` 与 `sample_dt_us`，确认摩擦轮 `RELAX` 态是否导致 Pitch CAN 帧清零或周期掉包 | 若无异常则保持 `RMMotorAncient` **零改动**；若实测确认有槽位干扰，再派 Codex 对 `RMMotorAncient` 合帧逻辑定点修复并回归验证 |

---

### Step C：Stage 5 分步实机自动辨识与渐进寻优（约 30–45 分钟，单变量递进）

严格遵循 `xrobot-skills` 消融实验规范：**每次只改变一个变量，在相同基准轨迹上量化对比，每步异常即自动回滚 `last_good`**。

| 序号 | 消融分组 / 步骤 | 核心操作 | 验收门控 |
|---|---|---|---|
| C1 | **Group 2：串级 PID 有界寻优** | `cli.py tune-pid`：先速度内环（`omg_p`, `omg_i`），再角度外环（`ang_p`, `ang_out_limit`）；离线仿真预筛后再上机 | 跟踪 RMS/P95 与调节时间显著优于 Group 1，无高频抖动/超限饱和；保存 `group2_tuned_pid` |
| C2 | **Pitch 慢扫重力与摩擦辨识** | 采集 `PITCH_SWEEP`（建议 `decim=5` 即 200 Hz，可录 20.48 s，低速 `0.06–0.08 rad/s` 覆盖安全区间），运行 `cli.py fit` 拟合 `pit_lc`、`pit_theta`、`pit_b`、`pit_tc` | 真实 `R² > 0.90`、留出集 RMSE 稳定、摩擦系数非负、符号与俯仰抬头方向一致 |
| C3 | **Group 3：优化 PID + Pitch 重力/摩擦前馈** | 在 Group 2 基础上仅叠加 C2 辨识出的 `pit_lc` / `pit_theta`（及摩擦前馈），跑与 Group 1/2 完全相同的基准轨迹 | Pitch 稳态误差与上下不对称性明显收敛，记录 `group3_pid_ff` |
| C4 | **动态惯量辨识（Pitch 多频正弦 + Yaw 多 Pitch 梯形）** | 采集 `PITCH_SINE`（如 `0.8 / 1.5 / 2.5 Hz` 组合）与 3 个不同 Pitch 姿态下的 `YAW_TRAP`（建议拉宽至 `-0.32 / -0.09 / +0.14 rad`），运行 `cli.py fit` | `j_pit` 与积分形式交叉验证误差合理；Yaw 归一化条件数正常（若共线则自动退回常值 `j_yaw0`）；记录 `delay_ms` 与 `tau_act` |
| C5 | **Group 4：电压域 MBC 状态反馈 → 渐进 ESO** | `cli.py tune-mbc`：① 先 `wo=0` 仅用刚体模型补偿 + 状态反馈优化 `(wn, zeta, wmax)`；② 再渐进增大 `wo`（`0 → 10 → 20 → 30...`，严格 `< 120`），一旦抖动/饱和抬头立刻停涨并回滚 | 同基准轨迹下全面对比 Group 1–4，择优确定最终方案；执行 **3 次重复运行** 验证指标一致、零故障、电机温度正常（`< 55°C`） |
| C6 | **生成四组同轨迹 A/B 对照报告** | `cli.py ab-report` 输出 Markdown 报告与 `User/helm.yaml` 参数片段 | 保留完整原始数据、失败回滚记录与定量对比表 |

---

### Step D：参数固化、正式 `Release` 固件复测与仓库收口（约 10 分钟）

1. **固化参数**：仅将择优确认的 PID / 前馈 / MBC 参数合入 `User/helm.yaml`（**绝不修改**既有 `reverse`、零点与限位方向配置）。
2. **重新生成并验证三套构建**：
   ```powershell
   xrobot gen -c User/helm.yaml
   cmake --preset Debug;   cmake --build --preset Debug
   cmake --preset Release; cmake --build --preset Release
   cmake --preset Ident;   cmake --build --preset Ident
   ```
   确认 `Debug`/`Release` 中 `GIMBAL_IDENT_ENABLE=OFF`（零调试符号、零额外开销）。
3. **烧录正式 `Release` 固件实机复测**：验证遥控器常规手控、小陀螺、失联保护、上下限位全部正常。
4. **Git 交付收口（全部实机验收通过后再执行）**：
   - 在 `Modules/FHU-RoboMaster/Gimbal` 做清晰 commit；
   - 生成同步补丁留存于主仓库 `patches/`；
   - 经你最终确认后 push 模块远端并更新 `xrobot.lock`。

---

## 三、应急回退速查（原板 Flash 无损恢复）

以下是历史命令模板。备份文件未随仓库提供，探针序列号和板卡 UID 已替换为占位符。
```powershell
& build/xrdap/bin/openocd.exe -s build/xrdap/openocd/scripts `
  -f interface/cmsis-dap.cfg -c "adapter serial <探针序列号>" `
  -c "transport select swd" -f target/stm32h7x.cfg -c "adapter speed 4000" `
  -c "program {build/backups/flash_<板卡UID>_20261227_222438_811.bin} 0x08000000 verify reset exit"
```
