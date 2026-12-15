# Lite3 工业园区短程步行

使用仓库内的工业园区和 Lite3 模型，在 Gazebo Classic 11 中演示四足机器人经过叉车、货柜旁的短程步行。程序只创建本次演示的本地 Gazebo 会话，在临时目录合成场景，不改变已有地图、默认启动、无人机控制或飞行流程。不需要 ROS 或真机。

## 运行

依赖：Linux、Gazebo Classic 11（含 C++ 开发头文件和 `gazebo.pc`）、支持 C++17 的 g++、pkg-config、Python 3。从仓库根目录运行：

```bash
bash simulation/lite3_park_walk/run.sh frames
```

Gazebo 在仿真时间 2.000 s（启步前）、5.437 s（行走中）和 11.040 s（停止后）各暂停一次。前两次点击左下角播放继续，第三次可直接关闭窗口。若不需要暂停，使用 `run.sh gui`。若只需数据和核验结果，使用：

```bash
bash simulation/lite3_park_walk/run.sh headless
```

入口打印本次临时目录，内有生成的场景与 `lite3.csv`。无界面模式还会生成 `result.json`。也可单独用 `python3 simulation/lite3_park_walk/report.py <本次目录>/lite3.csv` 核验。已有场景 `simulation/industrial_park/industrial_park.world`、站立世界 `simulation/quadruped_lite3/stand.world`、两个原模型目录缺一不可。

## 实测与边界

[RESULTS.json](RESULTS.json) 是一次 Gazebo Classic 11.10.2 图形运行（种子 42）的测量摘要；另一次云端无界面复跑的 11,040 行物理记录与图形运行逐字节一致。没有在 NUC 或真机验收。

- 站立 2.00 s、步行 7.04 s、再观察 2.00 s。行程 1.028 m，沿 +X 前进 1.020 m，横向偏移 −0.130 m。
- 两组对角足单独支撑各观察到 1,908 和 1,828 个 1 ms 采样帧，非足部碰撞 0 帧。最大横滚 0.93°，最大俯仰 1.47°。
- 终点四足着地，最后 1 s 相对该秒起点的最大水平偏移 0.053 mm。

步态为开环对角小跑，按足端参考解算角度，施加限幅关节力矩；保存的机体位姿是物理求解结果，不给机体设位置或施加推进力。沿用 Lite3 站立世界的 ODE 直接求解器和园区 1 ms 步长，不代表导航、精确直线跟踪、跨地形或真机能力。CSV 中机体与足心位置单位为米，速度为 m/s，姿态和关节角为弧度，力矩为 N·m；`contact` 为 Gazebo 物理接触，`other_contact` 为非足部接触。四足顺序为左前、右前、左后、右后。

