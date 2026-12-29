# wire-approach-uav

让无人机自主飞到**不带电**导线的正下方并平稳悬停。本仓库是 [DifferentialRobotics/Diff-Planner](https://github.com/DifferentialRobotics/Diff-Planner) 的 fork：转场避障沿用 Diff-Planner，最后一段的找线与接近由独立的 [`line_approach`](src/line_approach/README.md) 包负责。

> **目前只在仿真和合成录包中测试过。尚未接入真实飞控和传感器，不能用于实飞。**

避障规划会把导线当作障碍物绕开，而这里需要贴近导线，所以最后一段单独实现：

```text
起飞 → 转场到待命点 → 找线 → 对正 → 上升 → 悬停 → 后退 → 返航 → 降落
└── Diff-Planner ──┘   └────── line_approach ──────┘   └ Diff-Planner ┘
```

## 当前进度

| 阶段 | 内容 | 状态 |
| --- | --- | --- |
| 0 | [Diff-Planner 接口核查](src/line_approach/docs/interfaces.md) | 已完成 |
| 1 | 离线找线：雷达为主，近距离可用彩色图交叉检查 | 仿真 1～4 m 达标，5 m 未达标 |
| 2 | [接近控制与闭环仿真](src/line_approach/docs/approach.md) | 仿真达标，抗强阵风能力有限 |
| 3 | [ROS1 在线节点与控制权交接](src/line_approach/docs/nodes.md) | 仿真与回放通过，未上机 |
| 4 | [全流程仿真](src/line_approach/docs/full_mission.md) | **验收未通过**。实时串行复核 11/20，最新同步版本中途停止 |
| 5 | Jetson Orin Nano 上机与外场测试 | 未开始 |

阶段 1 的基准测试按 Mid-360 的稀疏点云、15° 前倾安装和 18 mm 线径建模，目标是识别率不低于 95%。

| 机器人顶部到导线 | 1 m | 2 m | 3 m | 4 m | 5 m |
| --- | --- | --- | --- | --- | --- |
| 识别率 | 98.6% | 97.4% | 96.2% | 95.3% | 90.0% |

各档均未认错线。**这些都是合成数据，尚未用真实录包验证**，方法与限制见[评估报告](src/line_approach/docs/report.md)。

## 快速开始

在不连接真机的 Ubuntu 20.04 + ROS Noetic 开发机上，先运行阶段 1～3 的测试，再单独运行全流程仿真。

```bash
git clone https://github.com/ykPuuu/wire-approach-uav.git
cd wire-approach-uav
git submodule update --init src/realflight_modules/px4ctrl
cd src/line_approach
source /opt/ros/noetic/setup.bash
bash tools/verify.sh
bash tools/full_test.sh 601 20
```

全流程测试接入规划器、航点程序和 `px4ctrl`，用合成数据模拟飞机和传感器。默认使用固定仿真步长，另提供实时压力测试。运行条件、逐次结果和限制见[全流程报告](src/line_approach/docs/full_mission.md)。回放自己的录包见[模块说明](src/line_approach/README.md)。

## 来源与许可

本仓库 fork 自 [DifferentialRobotics/Diff-Planner](https://github.com/DifferentialRobotics/Diff-Planner)，后者基于浙江大学 FAST-Lab 的 [EGO-Planner-v2](https://github.com/ZJU-FAST-Lab/EGO-Planner-v2)，感谢两个项目的开源贡献。避障规划的编译、仿真和实机使用方法见[上游说明](https://github.com/DifferentialRobotics/Diff-Planner#readme)。

本项目按 [GPL-3.0](LICENSE) 发布。
