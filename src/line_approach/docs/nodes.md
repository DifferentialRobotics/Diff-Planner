# 在线节点与指令切换报告

**2026-12-29 · 非带电模拟场景 · 阶段 3**

**阶段 3 的三项通过标准都已满足，还不能用于实飞。** Ubuntu 20.04 + ROS Noetic 下编译零报错，本包 7 项单元测试全部通过，回放合成录包时在线结果与离线结果逐帧一致。

另外把节点接到真实的 `px4ctrl` 程序前做闭环测试：14 个任务全部通过，换两组新种子再跑 28 次也全部通过。没有真实录包，没有上机。

## 1. 三个节点

```text
点云 + 里程计（+ 彩色图）→ line_detector ─ 找线结果 → approach ─┐
                                                              ├→ command_mux → px4ctrl
规划器 traj_server ─────────── /setpoints_cmd ────────────────┘
```

| 节点 | 作用 | 主要接口 |
| --- | --- | --- |
| `line_detector` | 每帧点云输出一次找线结果 | 发布 `/line_detector/sighting` |
| `approach` | 100 Hz 运行接近控制，只在接近期间发指令 | 服务 `/approach/start`、`finish`、`abort`，状态 `/approach/status` |
| `command_mux` | 决定哪一路指令送到 `px4ctrl` | 发布 `/command_mux/cmd`，来源 `/command_mux/source` |

- **不改规划器和飞控**　[px4ctrl_lio.launch](../launch/px4ctrl_lio.launch) 与原启动文件只差一处：`px4ctrl` 改为接收 `command_mux` 的输出。
- **平时透传**　接近开始前，规划器的指令原样转发。
- **规划器停发**　`traj_server` 飞完轨迹就不再发指令，由 `px4ctrl` 自己悬停。接近此时从飞机当前位置开始，结束后也停止发布，回到 `px4ctrl` 悬停。

## 2. 切换规则

| 情况 | 动作 |
| --- | --- |
| 遥控离开指令模式、PX4 退出 OFFBOARD、`px4ctrl` 状态异常或中断 | 立即停止发接近指令，拨回后也不会自动恢复 |
| 接近节点停止工作超过 0.1 s | 停止发布，`px4ctrl` 约 0.5 s 后悬停 |
| 遥控信号中断 0.5 s | 后退，因为此时飞手无法接管 |
| 里程计中断 0.2 s | 停止发指令 |
| 接近结束时规划器指令在 0.5 m 内 | 平滑交还 |
| 接近结束时规划器指令超过 0.5 m | 拦住，直到规划器指令回到飞机 0.5 m 内 |
| 缺里程计、遥控、找线结果或切换节点，或飞机不在自动控制下 | 拒绝开始接近 |

信号中断的超时用单调时钟计算，系统时间倒退时仍然有效。找线结果的时延仍要用系统时间，时间跳变会被当作丢线，飞机后退。

## 3. 测试结果

| 检查 | 42 次任务中的最差值 | 要求 |
| --- | --- | --- |
| 悬停横向误差 | 1.7 cm | < 5 cm |
| 悬停间隙误差 | 2.3 cm | < 5 cm |
| 实际最小间隙 | 0.98 m | ≥ 0.6 m |
| 接管后停发指令 | 收到遥控信号后 2 ms 内 | < 50 ms |
| 相邻指令的位置变化 | 7.6 mm | < 12 mm |
| 相邻指令的航向变化 | 0.15° | < 1.1° |
| 接近指令的加速度 | 不超过限值 | 0.3 m/s² |
| 找线结果的最大延迟 | 0.18 s（含模拟的 0.06 s 点云延迟） | < 0.3 s |

14 个任务包括：正常流程（纯雷达、加视觉）、规划器持续发指令、规划器停在 3 m 外、关闭指令模式、切回手动、遥控中断、导线消失、点云中断、里程计中断、接近节点退出、找线节点退出、无权限时启动、系统时钟倒退 25 s。遥控信号是 50 Hz，拨杆到停发还要再加最多约 20 ms。

**算力不足时会误判丢线。** 同时跑 15 个任务使测试机过载时，28 次中有 4 次未通过：3 次提前后退，1 次指令间隔过长。同样的种子在低负载下全部通过。过载时的动作是安全后退，但说明 Orin Nano 上的实际延迟必须在阶段 5 实测。

测试接入真实的 `px4ctrl` 程序，由[测试节点](../tests/ros_sim.cpp)模拟飞机、点云、遥控、MAVROS 和规划器。每个任务使用独立的本机 ROS master，不连接任何真机。

## 4. 测试中发现并修正的问题

- **系统时钟倒退**　测试机的时钟倒退过约 25 s，`px4ctrl` 当时退回了手动模式。本包的超时原先也用系统时间，现已改用单调时钟，并加了时钟倒退测试。控制库也改为先检查接管，再检查时间。**`px4ctrl` 本身仍受影响，上机时飞行中不能校时。**
- **图像晚到**　图像常比点云晚几毫秒，立即处理会误判缺图。找线节点现在最多等 60 ms。
- **航向角速度**　`traj_server` 在 `yaw_dot` 中填的是航向角，不是角速度。切换节点改由相邻两次航向计算。

## 5. 未验证

- 真实录包、真实雷达和相机。回放用的是 8 帧合成 rosbag。
- 真实的 `traj_server` 和规划器。规划器指令由测试节点模仿，完整流程属于阶段 4。
- PX4 固件和 MAVROS。飞机模型较简单，风扰动比阶段 2 轻，抗风结论仍以[阶段 2 报告](approach.md)为准。
- Orin Nano 上的延迟和占用。
- [相机启动文件](../launch/d435i_rgb_only.launch)只核对过参数，没有连接相机。
- 仓库自带的 `uav_utils` 单元测试在上游就无法编译（缺少 Eigen 头文件路径），不属于本包，没有改动。补上路径后仍然链接失败。

## 6. 使用

先在现场测量围栏，填入 [approach.yaml](../config/approach.yaml)。没有围栏，接近节点不会启动。找线配置同样须换成实测值。

```bash
roslaunch line_approach px4ctrl_lio.launch      # 代替 px4ctrl 的 run_ctrl_lio.launch
roslaunch line_approach approach.launch config:=/path/detector.yaml approach_config:=/path/approach.yaml
```

```bash
rosservice call /approach/start     # 规划器到达待命点并停稳后
rosservice call /approach/finish    # 悬停结束，后退
rosservice call /approach/abort     # 任意时刻中止，后退
```

`imu_is_body` 默认为 `false`，核实 IMU 与机体系重合后才能打开，否则找线节点拒绝处理点云。复现测试见 [README](../README.md)，单独运行在线测试用 `tools/ros_test.sh 输出目录`。

证据：[编译](../evidence/stage3/catkin-summary.log) · [单元测试](../evidence/stage3/tests.log) · [14 个任务与回放](../evidence/stage3/ros.log) · [逐次结果](../evidence/stage3/ros-results.csv) · [新种子 28 次](../evidence/stage3/ros-more.csv) · [接管时的节点日志](../evidence/stage3/takeover-console.log)
