# 感知处理开销与控制切换检查

基线为 `feat/full-sim` 的 `c141937`。本轮没有启动节点、仿真、录包回放或飞行硬件。第四阶段未重新验收。

## 固定输入对照

Ryzen 7 8845H，WSL Ubuntu 20.04，ROS Noetic，GCC 9.4，`-O3 -DNDEBUG`。在同一个进程里交替执行两个版本，单次取 7 轮中位数。编译结束后独立执行 3 次，表中给出各列的中位数，单位为微秒。

| 操作 | 基线 | 本轮 | 耗时减少 |
| --- | ---: | ---: | ---: |
| 20,000 点解码 | 112.29 | 98.27 | 12.5% |
| 101 点拟合 | 746.42 | 571.64 | 23.4% |
| 500 点拟合 | 2336.62 | 2058.21 | 11.9% |
| 2,000 个密集横截面点的拒绝判定 | 2394.68 | 1084.09 | 54.7% |
| 解码、读取 BGR、拟合、视觉扫描合计 | 1087.43 | 898.01 | 17.4% |

组合测试使用固定的 20,000 点缓冲区、640×480 的 BGR8 图像和固定坐标，不包含数据传输、时间配对、跨帧累积、控制周期或整机调度。单独取得 BGR 图像从 18.92 微秒降至约 0.017 微秒，原因是直接引用已有数据。该项不包含读取整幅图像的成本。

84 组固定坐标数组的 168 个候选结果逐项一致，包括位置、方向、曲率、坡度、跨度、内点数和均方根误差。该结果不代表真实导线识别率。Jetson 延迟、整机吞吐量和故障率均待测。

## 运行边界

- 在线 BGR8 只读视图仅在原消息存活期间有效，离线转换仍返回独立图像。RGB8 直接转换一次。常见连续 XYZ float32 走固定长度读取，其他布局保留原有逐字段处理。
- 单张图像或单帧点云的在线数据区上限为 64 MiB。在线图像历史同时限制为 20 张、0.5 秒、128 MiB。这些上限不包含 ROS 传输层的内存。
- 跨帧点云累积最多保存 512 帧和 100 万个经过空间筛选的点。超限时整窗失效并清空，避免残缺的窗口漏掉竞争导线。该上限和原有单次拟合最多 20,000 个区域内点的限制分别生效。
- 人工接管会打断向规划器交权时尚未完成的过渡。恢复仍需新鲜位置和邻近目标。飞控状态超过 2.5 秒未更新时接近控制不再使用旧的 OFFBOARD 标志。实际部署前须核对 `/mavros/state` 的发布间隔和消息头时钟。

## 复核方法

三个生产节点和三个任务测试版本均已编译。单独运行 `timing_checks`、`switch_checks` 和 `processing_checks`，常规构建及 AddressSanitizer、UndefinedBehaviorSanitizer 检查均通过。完整的 CTest 列表包含仿真，本轮没有运行。

以下命令在仓库根目录执行，只编译并运行内存对照测试。基线使用旧版源码和头文件，函数改名后与新版链接在一起。构建产物留在临时目录。

```bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
out=$(mktemp -d)
pkg=src/line_approach
git archive c141937 "$pkg/include" "$pkg/src" | tar -x -C "$out"
flags=(-std=c++17 -O3 -DNDEBUG -I/usr/include/eigen3 -I/usr/include/opencv4 -I/opt/ros/noetic/include)
old="$out/$pkg"
g++ "${flags[@]}" -I"$old/include" -Dextract_wires=baseline_extract -c "$old/src/lidar.cpp" -o "$out/lidar.o"
g++ "${flags[@]}" -I"$old/include" -Ddetect_image=baseline_detect -c "$old/src/vision.cpp" -o "$out/vision.o"
g++ "${flags[@]}" -I"$old/include" -Dbgr_image=baseline_image -Dunpack_cloud=baseline_unpack -Dbody_pose=baseline_pose -c "$old/src/ros_convert.cpp" -o "$out/convert.o"
g++ "${flags[@]}" -I"$pkg/include" -DLINE_COMPARE_BASELINE "$pkg/tests/processing.cpp" "$pkg"/src/{ros_convert,lidar,vision,perception}.cpp "$out"/*.o -L/opt/ros/noetic/lib -lrostime -lopencv_core -lopencv_imgproc -o "$out/compare"
"$out/compare"
```
