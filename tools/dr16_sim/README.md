# DR16 离线模拟器

在 Helm 工程根目录用 Python 3.10 以上和支持 C++17 的 g++ 运行。脚本临时编译电脑端接收器，运行结束后清理临时目录。可用环境变量 `CXX` 指定编译器路径。

```powershell
python SysID/tools/dr16_sim/run.py --report build/host_tests/dr16_report.json
python SysID/tools/dr16_sim/run.py --scenario vt13_fallback --trace
python SysID/tools/dr16_sim/run.py --script SysID/tools/dr16_sim/example.json --trace
```

第一条命令自动核对内置场景的结果、启动次数和补测次数。有断言失败时返回非零。第二条展示 DR16 离线而 CMD 仍在线的情况。第三条回放自定义动作，输出 `REPLAY`，只展示结果，不计作通过的测试。

## 回放顺序

1. 电脑送出 `prepare` 时，双拨杆在上档，摇杆和拨轮回中。状态进入 `WAIT_MID`。
2. 左拨杆从上档切至中档，右拨杆保持上档。模拟会话启动 T14。提前处在中档、只有电脑请求或单独拨杆都不能启动。
3. `freeze` 表示本段结束，进入读回。T14 的 `ok` 表示模型已通过检查。T15 的 `short` 表示记录完好但有效样本不足，模型只允许补测一次。T15 的 `ok` 进入 T16，`finish` 请求归还。
4. 用 `returned` 确认归还，等待左拨杆回上档，再用 `stopped` 确认双轴停机并进入 `DONE`。
5. 已经停止或结束的会话不会因输入恢复而自行启动。新回放从独立的空闲状态开始。

## 编写动作

参照 [example.json](example.json) 修改。每步表示一个 10 ms 的虚拟时间片，`remote` 是完整输入，未写的字段取默认值，不继承上一步。用 `repeat` 重复输入，电脑事件只发一次。

| 字段 | 取值及默认值 |
| --- | --- |
| `remote` | `{}` 为双上档且回中，`null` 为该拍没有收到帧 |
| `remote.left`、`remote.right` | `TOP`、`MID`、`BOT`，默认 `TOP`，`INVALID` 用于坏帧测试 |
| `remote.rx`、`ry`、`lx`、`ly`、`wheel` | 通道原始值，默认 1024 |
| `remote.keys`、`remote.mouse_x` | 键盘位掩码和鼠标横向增量，默认 0 |
| `pc` | `prepare`、`freeze`、`ok`、`short`、`finish`、`returned`、`stopped`，默认无事件 |
| `heartbeat`、`vt13` | 模拟电脑心跳和备用输入在线状态，分别默认 true、false |

## 验证边界

Python 生成 18 字节 DBUS 数据，电脑端 C++ 直接使用仓库内的 `DR16::ParseRC`、`CheckoutOffline` 与 `CMD::FeedRC`。通过仅用于主机测试的 `-fno-access-control` 检查解码结果和各输入源的在线状态。模拟不打开串口、CAN 或调试探针，不接入固件构建。

DR16 离线判定沿用源码的超过 100 ms。模拟会话额外检查两次有效帧的间隔。回中容差 ±33 和心跳超时 200 ms 为演示值。事件总线、线程、话题和硬件为替身。程序不覆盖串口字节重同步、真实调度、板上输出、姿态保持及物理急停。T14–T16 的结果由脚本给出，未运行真实采集、拟合或调参。
