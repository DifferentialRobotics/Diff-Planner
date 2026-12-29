# 导线识别与接近控制 · line_approach

从机载雷达点云中找出不带电的目标导线，并算出机器人相对它的位置。单帧打到导线上的点很少，所以先累积最近几秒的点云，再拟合带弧垂的导线，最后按测绘先验选定目标。

输出机器人顶部到目标导线的横向偏差、竖直间隙、航向偏差和世界坐标下的对应点。接近控制库据此生成对正、上升、悬停和后退的平滑设定点。三个 ROS1 节点把它们接到 `px4ctrl` 前面，目前只在仿真和回放中运行过，**还不能用于实飞**。

接近实际的稀疏点云仿真中，1～4 m 识别率为 95.3%～98.6%，5 m 为 90.0%，未达到 95% 目标。尚未用真实录包验证。

闭环仿真中，21 种正常与故障场景各 20 个种子全部通过，接入真实找线代码的 6 种场景也全部通过。向上强阵风和较强湍流下仍会超标，见[接近控制报告](docs/approach.md)。

[找线结果与限制](docs/report.md) · [接近控制报告](docs/approach.md) · [在线节点与切换](docs/nodes.md) · [接口核查](docs/interfaces.md) · [配置样例](config/fixture.yaml) · [原始测试输出](evidence/stage1_sparse/tests.log)

## 全流程仿真进度

阶段 4 尚未通过连续 20 次验收。实时串行测试的独立复核通过 11 次。后续同步版本在第一轮上升时人工停止。详见[测试报告和限制](docs/full_mission.md)。

## 在开发机复现

依赖 C++17、CMake ≥ 3.10、Eigen3、OpenCV 4（core 与 imgproc）和 yaml-cpp。在线节点和 rosbag 模式还需要 ROS1 Noetic（含 `mavros_msgs`），以及本仓库的 `quadrotor_msgs`、`uav_utils` 和子模块 `px4ctrl`。以下命令从本包目录运行。

```bash
git submodule update --init ../realflight_modules/px4ctrl
source /opt/ros/noetic/setup.bash
bash tools/verify.sh
```

脚本只在新的临时目录中构建，运行 CTest、合成评估、逐帧独立复算、rosbag 离线与在线回放、接近控制闭环仿真，以及接入真实 `px4ctrl` 程序的 14 个 ROS 任务，全程约 10 分钟。首行和末行显示结果目录。完整逐帧 CSV 和测试包留在本机，仓库提供汇总和 8 帧回放示例。无需飞控、相机或雷达。ROS 任务使用脚本自建的本机 master，不要在机载电脑上运行。

### 单独运行全流程仿真

在已加载 Noetic 环境的开发机运行。需要 PCL、`pcl_ros` 以及仓库内规划器和 `multipoint` 的依赖。建议在仅有回环网卡的独立网络环境中测试。请勿连接 MAVROS 或飞控。

```bash
bash tools/full_test.sh 601 20
```

脚本打印临时工作目录。每次任务保留 `trace.csv`、`commands.csv`、航点、配置和日志。核对 `ros/results.csv`、`ros/replay/online.log` 与 `audit.csv`，三者分别记录任务完成情况、在线回放及独立复算结果。更换种子起点可做另一组验收。少于 20 次、开启重新触发或调整杂点数量都只作为诊断。详见[全流程报告](docs/full_mission.md)。

### 仅运行纯 C++ 核心和合成评估

```bash
build=$(mktemp -d)
cmake -S . -B "$build" -DCMAKE_BUILD_TYPE=Release -DLINE_WITH_ROSBAG=OFF
cmake --build "$build" -j4
(cd "$build" && ctest --output-on-failure)
"$build/line_eval" --synthetic --csv "$build/frames.csv"
"$build/line_eval" --synthetic --lidar-only --csv "$build/lidar.csv"
# 接近实际的稀疏点云、15° 前倾。5 m 档未达 95%，因此退出码为 2
"$build/line_eval" --synthetic --mid360 --lidar-only --csv "$build/mid360.csv"
# 接近控制闭环仿真。加 --perception 则接入真实找线代码
"$build/approach_sim"
```

## 回放自己的数据

先在独立的 catkin 工作空间构建，或直接复用验证脚本输出的工作空间。配置文件中的测绘点、机器人顶部、相机内外参都是合成示例，实际数据必须替换。CSV 路径应为新文件。

```bash
source /opt/ros/noetic/setup.bash
work=$(mktemp -d)
mkdir "$work/src"
ln -s "$PWD" "$PWD/../Utils/quadrotor_msgs" "$PWD/../Utils/uav_utils" \
  "$PWD/../realflight_modules/px4ctrl" "$work/src/"
(cd "$work" && catkin_make -DCMAKE_BUILD_TYPE=Release -j4)
exe="$work/devel/lib/line_approach/line_eval"
"$exe" --bag /path/to/recording.bag --config /path/to/calibrated.yaml \
  --cloud /laserMapping/cloud_registered_body --imu-is-body --odom /ekf/ekf_odom \
  --image /camera/color/image_rect_color --csv "$work/observations.csv"
```

| 输入 | 约定 |
| --- | --- |
| `--cloud` | 默认 `/laserMapping/cloud_registered_body`，`sensor_msgs/PointCloud2`，浮点 XYZ，帧名 `imu`。须先核实 IMU 和机体系旋转、平移均为单位变换，再加 `--imu-is-body`，否则拒绝读取。也接受 `world` 帧点云，但 `/laserMapping/cloud_registered` 默认经过 0.5 m 体素降采样，不适合找线。不直接解码原始 Livox CustomMsg。 |
| `--odom` | 默认 `/ekf/ekf_odom`，`nav_msgs/Odometry`，父帧 `world`。空子帧须由使用者确认代表机体，支持 `body`、`base_link` 及显式确认的 `imu`。 |
| `--image` | 默认 `/camera/color/image_raw`。输入应已校正为针孔图像，BGR8 或 RGB8，分辨率与 YAML 一致。库不去畸变。若原图有畸变，请提供经校正的话题及对应内参。 |
| 纯雷达基线 | 显式加 `--lidar-only`，或在 YAML 中设 `enable_vision: false`。启用视觉时，雷达测得的竖直间隙小于 2 m 才进行视觉核验，缺图或不一致时拒绝输出位置。 |

程序按各话题的消息头时间戳取最近邻，默认最大偏差 50 ms。云时间须严格递增，里程计和图像时间不可倒退。无有效里程计时跳过该云并统计数量。未做运动补偿或 TF 自动推断。只有原始点云的旧录包需要先离线生成去畸变点云与位姿。无标注录包仅输出估计量和耗时，不能报告识别率。

## 读懂输出

- 局部世界系 Z 向上，机体为前、左、上。先验 `prior_world` 为目标跨段附近的粗测点，`prior_yaw` 是有方向的水平切线参考，单位 rad。没有先验时，几何相似的平行线无法仅靠局部观测确定身份。
- `robot_top_body` 为机体原点至机器人最高参考点的三维向量。相机旋转按行存储，将光学坐标映射至机体坐标。附带配置假定上视且图像顶部朝机头。
- 对沿先验方向定向的导线，`lateral_m` 左正右负。反转先验方向会反转横向符号。`gap_m` 是水平投影最近点与机器人顶部之间的竖直高度差。`yaw_error_rad` 为导线相对机头的航向误差，按 π 周期取最小差。沿线绝对位置无法由一条无标记的直线唯一确定。
- 仅 `confirmed` 的 `foot_x/y/z`、`gap_m`、`lateral_m` 和 `yaw_error_rad` 有效。其余状态输出 NaN。`hits` 仅计候选连续观测，不能代替身份确认。长时间断流后重新累计，已确认目标在当前跨段内保留身份约束，换跨段需显式 `reset()` 或分段回放。
- `tracking` 表示正在累计确认，`no_target` 表示无可信候选或 ROI 超限，`ambiguous` 表示候选歧义或身份跳变，`vision_missing` 表示视觉不可用，`inconsistent` 表示视线与雷达或历史观测冲突，`invalid` 表示位姿或时间无效。

## English summary

C++17 wire extraction, relative localization and approach control for a de-energized test fixture. Sparse registered scans are accumulated over up to 5 s before fitting. A surveyed span prior is required. The shared library has no ROS dependency. The Noetic reader processes registered XYZ clouds, odometry and rectified color frames without a ROS master. Only confirmed rows contain a pose. On a sparse synthetic Mid-360 model, recall is 95.3-98.6 % at 1-4 m and 90.0 % at 5 m, below the 95 % target. This does not establish field performance. The approach controller passes 21 simulated scenarios with 20 seeds each, and 6 scenarios with the real detector in the loop. Three ROS1 nodes run the detector, the controller and the command switch in front of the unmodified px4ctrl node, tested against a simulated vehicle and a synthetic bag only. It has not been connected to PX4 or a vehicle. Limits are listed in the [approach report](docs/approach.md) and the [node report](docs/nodes.md).

本包按仓库 [GPL-3.0](../../LICENSE) 发布。代码与文档由 AI 辅助编写。
