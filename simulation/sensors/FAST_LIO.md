# 原版 FAST-LIO 独立运动验证

这是传感器兼容性和室内短程位置验证。运行原仓库的 fast_lio/fastlio_mapping，只使用 Gazebo 射线和 IMU。未启动飞行器、PX4、任务控制、硬件驱动或 B 的模型。此实验不替代原控制器基线，不向 D 的 /delivery_sim/estimated/* 发布。

## 复现

在仓库根目录、Noetic 系统 Python、Gazebo Classic 11 和 [原台架依赖](README.md) 上运行。另需 numpy、rosbag、roslaunch、gazebo_msgs、libgazebo_ros_p3d.so、可用的用户命名空间和私有挂载。使用 build_ros1.sh 输出的临时工作区路径。下例为 NUC 实测路径，临时目录失效时先单独运行 bash build_ros1.sh，再替换成新输出的工作区根目录。

```bash
source /opt/ros/noetic/setup.bash
python3 -B -m unittest discover -s simulation/sensors -p 'test_*.py' -v
bash simulation/sensors/run_lio.sh /tmp/lidardrone-catkin.kCZ0kCro
```

逐次运行。脚本检查 FAST_LIO 源码一致性（忽略 Log）、二进制编译路径和 rospack 解析结果。以独立 PID、网络、挂载命名空间运行，只有回环可用。原程序无条件打开编译路径中的 Log，脚本在私有挂载中将它指向本次结果的 debug。墙钟上限 110 s。退出码 0 且本次 result.json 中 pass=true 才算通过。启动失败查看 core.log、sensors.log、server.log、lio.log，不得拿旧结果补齐。

Results 行给出 /tmp/delivery-lio.*。约 65 MiB 的 measurements.bag 保存下表七个话题，袋时间为各自 header.stamp。arrival.json 保留写入前的到达顺序检查，graph.json 记录启动时 ROS 主节点图，motion.world、revision、sha256 记录场景和版本。aligned.csv 保存仿真时间、插值真值、原始与平移后的位置及误差，result.json 保存统计。重算会覆盖该目录的 CSV 和 JSON 评分，需保留同目录 graph.json。

```bash
source /opt/ros/noetic/setup.bash
python3 -B simulation/sensors/score.py /tmp/delivery-lio.jRTqjvx7/measurements.bag
```

## 输入和时间模型

motion_world.py 将 sensors.xml 的 CPU block_laser 调为 20 Hz、180×33、水平一周、垂直 −7° 至 +52°，量程 0.1–20 m，保留 (0.101,19.99) m。Gazebo 每次输出整帧快照。timed.py 取第一帧 y<0 半圈和下一帧 y≥0 半圈，保留各自测得的 XYZ。两次曝光间隔须在 45–55 ms 内，缺失或空扇区不补点。header 为第一帧仿真时间，前半 time=0，后半为两个原始时间戳的实测差（float32 秒）。每约 100 ms 产生一帧，实际覆盖约 50 ms。两次曝光间存在真实的仿真运动，扇区内无滚动扫描。只验证插件报告的采样时刻，没有独立测量内部渲染延迟。

采用 FAST_LIO/src/preprocess.h 和 preprocess.cpp 的类型 2 字段约定。XYZ、intensity、time 为 float32，ring 为 uint16。当前插件仅输出未命名的全零通道，intensity=0 表示无反射率测量。`motion_world.py` 与 `timed.py` 共用 `mid360.py` 的 33 行角度。第 i 行俯仰角为 −7° + i × (59°/32)，i 从 0 到 32。ring 为按俯仰角最近邻确定的仿真行号，水平线最近的是第 4 行（+0.375°）。feature_extract_enable=false，point_filter_num=1，timestamp_unit=0。末点 time>0，避免 Velodyne 分支在缺时间时按方位角推算。类型 3 另需 t 等字段。原 MID-360 类型 1 需要真实的 CustomMsg 线号、标签及纳秒偏移，详见 [原始接口](README.md)。仿真只采用 MID-360 的标称垂直视场，未复现其扫描图案或硬件线号，不能用于评价其逐点去畸变。

## 给 D 的启动契约

仅在独立新主机图上使用 run_lio.sh。它设置 /use_sim_time=true，gzserver -u 暂停启动，Gazebo 独占 /clock。timed.py 同时承担 IMU 过滤，不能与原快照 adapter.py 同启。fastlio.launch 通过公共参数和绝对话题重映射启动原节点，未经审查不能直接合入共享 launch。record.py 等待发布者连接，按预设仿真时间安排力后解暂停，无真值反馈。前 3 s 静止供初始化，初期可能出现一次 No point, skip this scan!，首个配对输出须早于 1.5 s。

| 话题 | 类型 | frame_id | 频率 |
| --- | --- | --- | --- |
| /delivery_sim/sensors/raw/cloud | sensor_msgs/PointCloud | lidar_link | 20 Hz |
| /delivery_sim/sensors/raw/imu | sensor_msgs/Imu | imu_link | 200 Hz |
| /delivery_sim/sensors/timed | sensor_msgs/PointCloud2 | lidar_link | 10 Hz |
| /delivery_sim/sensors/imu | sensor_msgs/Imu | imu_link | 200 Hz |
| /delivery_sim/lio/odom | nav_msgs/Odometry | camera_init → body | 10 Hz |
| /delivery_sim/lio/cloud | sensor_msgs/PointCloud2 | camera_init | 10 Hz |
| /evaluation/truth | nav_msgs/Odometry | world | 100 Hz |

IMU 姿态清除并标记不可用，只保留角速度和比力。雷达和 IMU 与台架 FLU 原点重合，固定外参 T=0、R=I。软件时间同步关闭、偏移 0。原节点使用 /clock、timed 和 imu，输出均在第二次曝光时刻。p3d 真值仅供记录和离线评估。score.py 验证发布者、估计器和输入适配器的订阅集合、IMU 值、原始扇区重建、时间戳、输出有限 XYZ 和姿态、云和里程计配对。要求各流多于 90 条，覆盖至 10.8 s，最大间隔 IMU 12 ms、真值 30 ms、其他 160 ms。

台架在 (0,0,1.5) m 起步，无重力下落，质量 1 kg。3、5、6、8 s 分别施加 +X、−X、+Y、−Y 的 0.75 s 力，幅值 0.8、0.8、0.6、0.6 N。世界和初始机体系同向。离线按里程计时刻线性插值真值，仅平移首样本原点，不拟合比例、时间或旋转。位置对齐公式为 p_lio(t) − p_lio(t0) + p_truth(t0)。该真值平移只供评估。D 后续需用独立已知初始位姿、真实挂载和唯一 TF 链转换位姿与注册云，不能直接改 frame_id 或用真值做估计输入。未验证原节点 twist、协方差或完整动态 TF。

## 本台架的历史诊断阈值与结果

以下记录来自原 ±25° 运动模板。改用新视场后未重跑这些台架评分，它们不参与航点飞行验收。

以下阈值是本次短程试验选择的工程检查，未经项目验收确认。真值终点 Δx>1 m、Δy>0.75 m，3–8.75 s 三维位置 RMSE ≤0.10 m，全程峰值 ≤0.20 m，终点误差 ≤0.10 m，9 s 后相对首个静止样本最大漂移 ≤0.05 m。

NUC 的 HEAD 为 60ef9be40d1b8f88827c94287e978c33f5655d57，工作树另有未提交改动。二进制 SHA-256 为 b4bc21aadfbddbc4d1da4a68b1a6a97fe3696d7547f433162aef7ff65b169a05。两次完整入口均通过，首末输出 0.4–10.9 s，各 106 对输出，每帧 5940 点，真值位移 (1.2016,0.9012,0) m。

| /tmp/delivery-lio. 后缀 | 全程 RMSE m | 运动 RMSE m | 峰值 m | 终点 m | 静止漂移 m |
| --- | ---: | ---: | ---: | ---: | ---: |
| jRTqjvx7 | 0.03005 | 0.03547 | 0.05146 | 0.03222 | 0.00138 |
| NtQuUlP6 | 0.03005 | 0.03546 | 0.05147 | 0.03219 | 0.00134 |

仅覆盖理想无噪声、水平无旋转、封闭房间、短时平移。尚未验证高度变化、转动、传感器噪声、遮挡、长程漂移、A 场景、B 模型、实验估计闭环或原任务控制。
