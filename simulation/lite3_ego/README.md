# EGO-Planner 驱动 Lite3 走到一个配送点

这个可选实验在独立场景中运行原工程的 `ego_planner_node` 和 `traj_server`。可选择空旷平地或单个静态障碍物。独立跟踪器通过 [Lite3Motion.set_velocity()](../lite3_motion/motion.py) 驱动 r3 的 12 个关节。地面节点确认实际移动、接近目标并停稳后，向 `/delivery/robot_arrived` 发送一次 `true`。

范围限于 ROS 1 Noetic 和 Gazebo Classic 11。里程计来自 Gazebo P3D 的躯干真值。单箱绕行可选择仿真 MID-360 在线点云或已知碰撞体地图。没有无人机、PX4、MAVROS、实机接口或空地交接接收方。这里只验证流程，不评估传感器、定位或轨迹精度。

## 在 NUC 运行

从仓库根目录以普通用户运行。需要项目现有的 Noetic 编译工作区、`gazebo_ros`、`gazebo_plugins`（P3D，雷达模式还需要 `block_laser`）、ROS 1 的 `tf`、`sensor_msgs` 和 `rosbag`、Python 3 的 NumPy 和 PyYAML，以及 [关节模块的构建依赖](../lite3_motion/README.md)。系统需要支持非特权用户命名空间、`unshare`、`ip` 和 `flock`。

```bash
# 不启动 ROS 或 Gazebo
bash simulation/lite3_ego/run.sh --test

# 独立的无窗口单目标实验，默认 world 坐标为 (1.20, 0.30, 0.35) m
bash simulation/lite3_ego/run.sh --run

# 实时雷达绕行，唯一目标为 world 系 (4.00, 0.00, 0.35) m
bash simulation/lite3_ego/run.sh --mid360

# 旧对照入口，同一实体箱体、地面、目标，提供已知地图
bash simulation/lite3_ego/run.sh --detour
```

脚本在 `/tmp/lidardrone-catkin.*` 中寻找与当前 `src/planner` 一致的 [build_ros1.sh](../../build_ros1.sh) 编译产物。若没有可用工作区，在满足原工程构建依赖后运行 `bash build_ros1.sh`，将它输出的工作区根目录赋给 `EGO_WS`。不需要启动任何飞行节点。

```bash
# 可显式指定已有工作区、证据根目录和本次唯一目标的 x、y
EGO_WS=/tmp/lidardrone-catkin.XXXXXXXX \
RESULTS_DIR="$HOME/lite3-results" \
bash simulation/lite3_ego/run.sh --run 1.20 0.30
```

默认结果根目录为 `${XDG_STATE_HOME:-$HOME/.local/state}/lidardrone/lite3-ego`。每次运行都会打印新建的 `ground.XXXXXXXX`、`mid360.XXXXXXXX` 或 `detour.XXXXXXXX` 目录。结果目录应在 `/tmp` 和仓库仿真目录之外。`--run` 可指定距原点 1 至 3 m 的目标。两个绕行入口共用固定目标。无参数时显示用法并退出。

运行器先获取工程共用的非阻塞锁。锁被占用时退出码为 3，不打断现有实例。新的网络命名空间只有回环接口，ROS 和 Gazebo 各用一个私有主进程。私有 `/tmp`、`/dev` 和 PID 空间隔离宿主套接字、设备与进程。编译工作区以只读方式挂入。场景、启动文件、插件、日志、录包均在结果目录生成。

## 一次目标如何执行

| 环节 | 实际数据路径 |
| --- | --- |
| 里程计 | [prepare.py](prepare.py) 在独立 r3 场景副本中加入 P3D。它以 100 Hz 发布 `/lite3_ego/odom`，位姿在 `world`，速度在 `TORSO`。跟踪器直接读取这个带仿真时间戳的 `nav_msgs/Odometry`。 |
| 规划输入 | [ground.py](ground.py) 用当前姿态将线速度转回世界系，在 `/lite3_ego/planner_odom` 保留实际 XY 和世界系水平速度，设定平面 z 为 0.35 m、垂速为零。原 [odometryCallback](../../src/planner/planner/plan_manage/src/ego_replan_fsm.cpp) 直接读取世界系速度。 |
| 单次调度 | 驱动站稳、原节点及录包连接就绪后，地面节点先发 `false`，再发一个 `world` 系 `PoseStamped` 到 `/lite3_ego/goal`。该话题只接原规划器的 `offbCallback` 和录包器。 |
| 原生规划 | 以 [ego.launch](../avoidance/ego.launch) 生成独立启动文件，沿用原 `flight_type=4` 输入和重规划逻辑。地面实例的速度、加速度和控制点间距分别为 0.14 m/s、0.30 m/s²、0.16 m。原节点发布 `/lite3_ego/ego/planning/bspline`。 |
| 轨迹采样 | 原 [traj_server](../../src/planner/planner/plan_manage/src/traj_server.cpp) 以 100 Hz 输出 `/lite3_ego/planned`（`quadrotor_msgs/PositionCommand`）。每次重规划有新的轨迹 ID。 |
| 关节执行 | [tracker.py](tracker.py) 只使用匹配同一 ID 的样条与参考、当前里程计和关节驱动状态，不订阅目标或 `/gazebo/model_states`。按仿真时间每约 20 ms 发送一次 `base_link` 速度。插件以 1 ms 步长施加关节力矩。 |
| 停稳与反馈 | 跟踪器发出 `stop()`，等待驱动报告 `stopped`。[arrival.py](arrival.py) 用新的里程计与驱动观测独立核实运动和到达条件。唯一的反馈发布者是 `/lite3_ground`，消息类型为 `std_msgs/Bool`。 |

[控制律](control.py) 在世界系用参考水平速度做前馈，叠加位置误差乘以 1.4 s⁻¹。按当前里程计偏航旋转到机体前向和左向。角速度为归一化航向误差乘以 1.5 s⁻¹，限于 ±0.40 rad/s。三轴请求一起交给既有接口做限幅、平滑加减速和超时保护。拒绝未转换的坐标系、非平面轨迹及无效数据。没有直接控制底座或设置模型位姿的路径。

轨迹服务器到达样条时长时停止发布。跟踪器根据节点向量和开始时刻算出每条样条的结束时刻。只有末采样与结束时刻相隔不超过 35 ms，且已实际跟踪该 ID，才允许正常收步。旧轨迹与新采样交错时不续发运动。参考或里程计过期、ID 持续不匹配、时钟停止或跳变、驱动重启等会终止本次跟踪，禁止发送成功反馈。执行器自身还有 0.20 s 的独立超时。

## 实时点云绕行 `--mid360`

两个绕行入口中的箱体范围均为 x ∈ [1.7, 2.1]、y ∈ [−0.2, 0.4]、z ∈ [0, 2.0] m。起点和目标之间的直线穿过实体。只发送一个目标，绕行侧由原规划器选择。

[prepare.py](prepare.py) 从项目的 [运动雷达场景](../sensors/motion_world.py) 提取一只 CPU 射线传感器，安装在 r3 的 `TORSO` 原点正上方 0.14 m，朝向一致。实际地面、箱体、躯干碰撞体、惯性和 ODE 配置保持不变。水平一周 180 列，垂直 −7° 到 +52° 共 33 行，20 Hz，每帧 5,940 条射线。这里用规则整帧快照近似 MID-360 的视场，没有模拟实物的非重复扫描、逐点时序、反射强度或噪声。

| 话题（均在 `/lite3_ego/mid360/` 下） | 发布者 | 含义 |
| --- | --- | --- |
| `raw` | `/gazebo` | 原 `block_laser` 的完整 `PointCloud`，保留原始时间头与截断量程 |
| `time` | `/gazebo` | 同一传感器上的 [RayClock.cc](RayClock.cc) 发布 `TimeReference`，`time_ref` 对应原帧时间头，`header.stamp` 是 Gazebo 报告的本帧测量时刻 |
| `points` | `/lite3_mid360` | `lidar_link` 下的有效回波，修正 Classic 中点投影，包含地面 |
| `world` | `/lite3_mid360` | 以测量时刻配准、去除地面后的 `PointCloud2`，直接重映射到原规划器的 `~grid_map/cloud` |

本机 Classic 11 的 `block_laser` 在射线回调中读取尚未推进的 `LastUpdateTime()`。走动时直接以该旧时间配准会把远处地面投到障碍高度。取时插件在同一传感器的 `ConnectUpdated` 回调中将上一次更新时间与本次 `LastMeasurementTime()` 配对，不改射线、动力学或仿真时钟，也不加固定补偿。`--mid360` 运行时在独立结果目录编译此插件。

[lidar_node.py](lidar_node.py) 等录包连接就绪后，只接收原始点云、传感器时间、P3D 里程计和仿真时钟。[rays.py](rays.py) 复用工程 [射线角度约定](../adapters/ray_grid.py)，保留 (0.101, 19.99) m 的回波。在测量时刻用相邻 P3D 位姿做线性位置插值和短弧四元数归一化线性插值，计入安装偏移、横滚、俯仰和偏航。仅保留世界系 z > 0.10 m 的点，保留其真实 XYZ。此去地面方法只适用于本平地试验。

原 `GridMap` 在每帧非空云到达时重建局部膨胀占用区。为使三维搜索只在地面规划层内绕行，本次独立启动文件将 `ground_height` 和 `map_size_z` 分别设为 0.30 m、0.10 m，唯一层中心在 0.35 m。该设置不移动地面或机器人。分辨率仍为 0.10 m，XY 膨胀参数仍为 0.59 m，原代码在 z 方向扩一格。看不见的箱面不补点，也不把先验箱体填入地图。

旧 `/lite3_ego/obstacle` 不允许有发布者，录包器保留监听以检测误接。地面观察器 `LiveMap` 只读。它从场景读取箱体几何用于核对已生成的实体、直线受阻和实际绕行，不向 EGO 或跟踪器提供几何信息。发送目标前要求当前点云及原生占用图就绪、两端空闲且直线被占用格阻断。行进中持续检查消息更新和接触，停稳及反馈沿用下文的原条件。

[review_lidar.py](review_lidar.py) 逐帧以原始量程、时钟配对及里程计重建两路点云，与录包的浮点数组核对。又按 `GridMap::cloudCallback` 的膨胀规则从实时回波重算占用格。原地图没有有效头时间，按接收时刻查找此前 0.25 s 内已录到的、能重建完整占用格集合的帧。相同格集合可能来自多帧，这个检查不能唯一确定具体回调。现场判断和离线复核都不向规划器回灌录包。

## 已知地图对照 `--detour`

1. [obstacle.py](obstacle.py) 只在实验场景副本中加入可见的静态碰撞箱 `parcel_block`。其实际范围为 x ∈ [1.7, 2.1]、y ∈ [−0.2, 0.4]、z ∈ [0, 2.0] m。起点到配送点的连线穿过箱体。脚本不给出绕行方向或中间点。
2. [obstacle_map.py](obstacle_map.py) 从生成的 `ground.world` 中读取碰撞几何，按原 [GridMap](../../src/planner/planner/plan_env/src/grid_map.cpp) 的 0.1 m 分辨率生成 480 个体素中心，在 `/lite3_ego/obstacle` 以 4 Hz 发布世界系点云。沿用原 0.59 m 膨胀参数，原节点在 XY 各向外扩 6 格。地面节点核对 Gazebo 模型位置、`/lite3_ego/ego/grid_map/occupancy_inflate` 的 288 个平面占用格、直线路径受阻和两端空闲，再发送唯一目标。原地图没有有效头时间，按 ROS 仿真接收时间核对。
3. 轨迹和关节控制与空场一致。跟踪器不读取箱体、点云、膨胀栅格或目标。它只跟踪原轨迹服务器的最新有效参考。绕行任务较长，单独延长运行超时，原生规划、到达和停稳条件不变。
4. 里程计路径必须从箱体前方绕至后方。每个物理步检查 Lite3 所有碰撞体与箱体之间的接触，包含四足。累计接触步数 `obstacle_steps` 同时写入 `physics.csv` 和驱动状态。任何一次接触都会阻止成功反馈。既有空场不启用这个观察项。
5. [review_detour.py](review_detour.py) 从录包检查地图和模型，分别核对第一条完整样条、实际执行期间的服务器采样、Gazebo 真值及 1 ms 物理记录。逐线段检查路径穿过箱体 x 范围时是否始终位于同一侧，避免在两个稀疏样本间穿箱。另统计每个三次样条段的四点包围盒与实体分离的段数。包围盒相交时仅凭此项无法判定碰撞。记录中的中心距离是躯干中心到箱体平面的距离，不能代表全身最小净空。

## 判断和复核

沿用 [项目地面指标](../metrics/proposed.json) 和 [原驱动停稳逻辑](../lite3_motion/MotionPlugin.cc)。实际水平位移至少 0.50 m，停稳时距目标不超过 0.35 m。驱动目标与步态参考均须归零，四足同时接地、无其他接触，三维线速度不超过 0.02 m/s、角速度不超过 0.10 rad/s，连续维持 1 s。停稳前的短暂静止会重新计时。只收到目标、样条结束、速度归零或一条 Bool 均不足以判定通过。

[review.py](review.py) 在录包正常关闭后核对话题发布者、目标次数、样条与原服务器采样、里程计到机体系的速度计算、驱动实际接收、关节反馈和 Gazebo 位移。另从 1 ms 物理记录逐帧复核停稳窗口及反馈先后。空场、已知地图和实时雷达的成功标志分别为 `LITE3_EGO_PASS`、`LITE3_EGO_DETOUR_PASS` 和 `LITE3_MID360_PASS`，均应同时看到 `exit=0`。

| 文件 | 用途 |
| --- | --- |
| `ground.bag`、`rosbag.json` | 原始 ROS 消息、发布者、消息数量、阶段与反馈时刻 |
| `bsplines.json`、`planned.csv` | 每次规划的起始时间、次数、节点向量、三维控制点，以及原轨迹服务器实际输出 |
| `initial_spline.csv` | 绕行场景中第一条完整样条的离线采样，后续重规划会替换其未执行部分 |
| `maps.csv`、`occupied_xy.csv` | 规划输入和 EGO 地图的时间、数量及摘要，以及从原节点输出解出的占用格中心。实时模式保存发目标前能重建的最近一张图 |
| `lidar.xml`、`lidar.log`、`scans.csv` | 实时模式的安装与扫描参数、运行日志、逐帧测量时间与原始时间、位姿插值区间、有效回波数与规划点数 |
| `clouds.npz`、`map_matches.csv` | 所有完整配对的局部点云、世界系规划点云，以及各占用图能否从近期实测点重建 |
| `before_goal_local.pcd`、`before_goal.pcd`、`crossing.pcd`、`arrival.pcd` | 目标下发前雷达系有效点，以及下发前、穿过箱体中心线时、到达时的单帧世界系规划输入 |
| `odom.csv`、`planner_odom.csv`、`control.csv` | 躯干里程计、平面规划输入、每次跟踪所用时间戳和速度 |
| `truth.csv`、`physics.csv` | 模型真值按 bag 接收时间导出，物理记录按仿真步保存真值、足端、接触、关节位置与力矩 |
| `events.jsonl`、`review.json`、`exit.log` | 调度和反馈顺序、离线结论及退出码 |
| `ego.log`、`tracker.log`、`ground.log`、`gazebo.log` | 原始规划、跟踪、到达与仿真日志 |
| `graph-*.json`、`nodes.txt`、`params.yaml` | 进程和话题归属、原生节点与运行参数 |
| `reproduce.txt`、`task.json`、`*.sha256` | 复现命令、目标配置和输入文件摘要 |

读取实时模式导出的单帧点云。`ray_id` 与 `local_xyz` 共用下标，行号为整除 180 的商，列号为余数。世界系点云已去地面，有独立的变长索引。

```python
import numpy as np
with np.load("clouds.npz") as c:
    i = 0
    local = c["local_xyz"][slice(*c["local_offsets"][i:i+2])]
    world = c["world_xyz"][slice(*c["world_offsets"][i:i+2])]
    print(c["stamp_ns"][i], c["raw_ns"][i], local.shape, world.shape)
```

可复制完整结果目录后在副本中离线复核。此命令只读取已有消息并重新导出派生表，不会向 ROS 发布任何内容。

```bash
# 当前目录为结果副本，EGO_WS 指向运行时对应的编译工作区
source "$EGO_WS/devel/setup.bash"
python3 -B -m lite3_ego.review
```

## 本机验证记录

### 实时雷达绕行

2026-12-17 在 NUC 以独立源码副本运行 `--mid360`。最终试次 `mid360.FJ8UfYiM` 返回 `LITE3_MID360_PASS`，退出码 0。地面节点发送一个目标。发目标前 3.505 s 的实测云有 269 个去地面回波，能重建 3.520 s 原 EGO 输出的 252 个平面占用格。固定地图话题没有发布者。

从 3.553 s 发目标到 65.141 s 录得 `true`，1,232 帧规划输入都能由原始回波、传感器时间和 P3D 复算。560 帧原生占用图都能匹配此前收到的实测点云。启动至到达的非空图共 589 帧，全部匹配。41.860 s 一帧仍有 19 个远处地面点通过高度筛选，z 约 0.101 至 0.105 m，未进入规划层。这里不据此评价传感器精度。

首条样条、实际服务器参考和 Gazebo 真值均从 −y 侧通过，箱体接触 0 步。原规划器共发布 51 条样条，跟踪器通过 `set_velocity()` 发出 2,896 次跟踪请求，逐次核实驱动接收。水平净位移 3.948 m。63.709 s 开始收步，65.110 s 驱动报告连续四足停稳 1.008 s，65.140 s 地面节点发布到达，录包接收晚 1 ms。该次 `ground.bag` 的 SHA-256 为 `77c0588c722de78c30d626b894b5a225edcd18ea1fec0c1705754aa942d416b0`。

### 已知地图单箱绕行

2026-12-16 在 NUC 两次运行 `--detour` 均得到 `LITE3_EGO_DETOUR_PASS`、退出 0。以干净源码复跑的 `detour.IXBcKo30` 为例，录包只有一个目标。原规划器产生 1 条初始样条和 50 次重规划。初始完整样条已从 −y 侧绕行，全部 1,101 个样条段的控制点包围盒均与实体箱分离。

在箱体中心线 x = 1.90 m 处，执行中的服务器参考 y 约 −1.589 m，Gazebo 真值 y 约 −1.595 m。Lite3 与箱体接触 0 步，水平净位移 3.964 m。仿真时间 38.936 s 记录躯干中心已越过箱体后沿，66.359 s 开始收步，67.810 s 驱动报告停稳，67.829 s 发布 `true`。该次 `ground.bag` 的 SHA-256 为 `3546a1d4575de2378ecc55242153ab6264af9e5fd3468f72fa39651cc056ce32`。

### 空场

2026-12-16 在 NUC 对默认单目标做了两次独立实跑，均返回 0。空场基线试次 `ground.rU07HWPG` 录得一个目标、原规划器 4 条连续样条、1,505 个服务器参考和 721 条经驱动确认的跟踪请求。Gazebo 水平位移 1.191 m。仿真时间 18.589 s 开始收步，20.280 s 驱动报告停稳，20.296 s 发布 `true`。记录数会随进程调度变化。

原始录包与运行日志保留在本机结果目录，未纳入源码。该次 `ground.bag` 的 SHA-256 为 `f7fab5e1a101527238c3bc3e4adba3db80ff8f70fa2ea703899b3abe3fc59ff3`。
