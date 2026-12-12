# 单机定障绕行

在仓库根目录使用 Bash。依赖仓库 [构建说明](../../README.md) 和 [仿真基线](../README.md) 中的 Noetic、PX4 v1.15.2、Gazebo Classic 11.15.1、MAVROS 1.20.1 和 EGM96，另需 ROS Noetic 的 gazebo_ros、gazebo_msgs（含 libgazebo_ros_api_plugin.so）。使用系统 Python 3.8。GUI 需要本地 DISPLAY 和 gzclient。

```bash
# 默认从当前源码构建，终端先打印 Results 目录，编译进度见该目录的 build.log
bash simulation/run_avoidance.sh

# 复用第一步输出的工作区，填入 devel 的父目录
export EGO_WS=/tmp/lidardrone-catkin.XXXXXXXX
bash simulation/run_avoidance.sh
bash simulation/run_avoidance.sh --gui
unset EGO_WS
```

复用时自行确认工作区对应当前源码。首次构建需联网获取固定 SDK2，离线可按仓库说明设置 SDK2_ARCHIVE。仿真期间只允许回环网络。GUI 运行时会弹出 Gazebo，任务结束窗口自动关闭。可能出现在线模型库不可达和桌面配置写入警告。GUI 进程状态与闭环指标分开判断，若没有窗口可检查 gui.log。

### 数据流与范围

- 每轮创建独立用户、网络、PID 命名空间和 PX4 工作目录。只启用 lo，独立 ROS master、Gazebo master 和 /delivery_sim ROS 命名空间，Gazebo 原生状态及 /clock 为全局话题。MAVROS 地址为 `udp://127.0.0.1:14540@127.0.0.1:14557`，GCS 为空，使用 PX4 自带的串口禁用版 Iris。无需真实设备或外部桥接。请只使用启动脚本。
- delivery.world 固定 Iris 出生点 (0,0,0.2)，落稳后起飞至 (0,0,1.5)，配送点 (6,0,1.5)，单位米。橙色静态碰撞箱中心 (3,0.25,2)，尺寸 (1,1.5,4)，绿色垫标记终点。模型位置、障碍尺寸和目标在世界坐标中定义，数值轨迹会随仿真调度略有不同。
- /gazebo/model_states 的 Iris 位姿和速度转发到 /delivery_sim/truth，作为 EGO 里程计和实际位置来源。已知场景的碰撞箱按 0.1 m 体素生成静态点云，发布到 /delivery_sim/obstacle。地图膨胀配置 0.59 m。此实验假设已知障碍，不评估探测性能。
- 确认连接、真值、地图和目标订阅者后在模拟器内进入 OFFBOARD 并解锁。起飞稳定后仅发送一次配送点。仓库 ego_planner_node 生成、重规划 B 样条，traj_server 发布 /delivery_sim/planned。任务节点按 MAVROS 本地位置加上规划点与 Gazebo 实际位置之差发送本地 ENU 位置设定值。按轨迹 ID 匹配 B 样条，以首尾有效节点之差计算时长。仅当仿真时钟已到轨迹终点、最后指令距样条结束不超过 0.15 秒（end_gap_s）且距目标不大于 0.175 m，才开始终点保持验收。飞行结束由 PID 命名空间销毁模拟进程，不演示着陆。
- 未启动实机任务管理器 offb_NAV、FAST-LIO、相机、地面机器人或项目的硬件脚本。任务不使用指令反馈生成里程计。

### 验收与复核

控制循环约 40 Hz。以首次观测到模拟器已解锁且处于 OFFBOARD 为计时起点，计入起飞，使用单调墙钟计时。45 秒内到达并连续保持至少 1 秒，三维欧氏误差 ≤ 0.35 m。启动等待最多 55 秒，任务进程和隔离环境另设 110 秒和 140 秒上限，编译另计。断连、真值或本地位置超时、意外模式变化、采样间隔超过 0.5 秒、无轨迹和净空不足等会导致失败。失败后检查 result.json 的 stage 和 reason，以及各进程日志。

净空按采样点计算。用半径 0.35 m 球体近似 Iris，以箱体中心 c、全尺寸 s 及飞行器中心 p 定义 q = abs(p − c) − s/2。净空为 ‖max(q,0)‖₂ + min(maxᵢ qᵢ,0) − 0.35 m。规划和实际采样的最小净空都须 ≥ 0.20 m。该值是几何近似，不保证采样间连续轨迹或真实机体净空。

每轮结果目录为 `${XDG_STATE_HOME:-$HOME/.local/state}/lidardrone/avoidance.*`。actual.csv 记录从解锁到验收的 Gazebo 真值，planned.csv 记录控制循环实际取到的新轨迹指令样本，不含起飞段和重复保持指令。两者列为 elapsed_s、x、y、z、clearance_m，时间为控制循环采样时刻。result.json 包含 pass、reason、stage、elapsed_s、min_clearance_m、planned_min_clearance_m、arrival_error_m 和样本数。早期失败时可能无轨迹或数值，构建失败见 build.log。程序退出码 0 表示通过。

```bash
python3 -B simulation/avoidance/verify.py
python3 -B simulation/avoidance/verify.py /path/to/avoidance.XXXXXXXX
```

无参数时检查几何、碰撞体一致性和直线路径受阻。传入一个或多个结果目录后，额外复核时间和样本数、两条轨迹的侧向绕行、净空、终点保持和报告指标。仅在结果为通过且离线复核也通过时接受该轮。
