# EGO-Planner 驱动 Lite3 走到一个配送点

这个可选实验在空旷平地上运行原工程的 `ego_planner_node` 和 `traj_server`。独立跟踪器通过 [Lite3Motion.set_velocity()](../lite3_motion/motion.py) 驱动 r3 的 12 个关节。地面节点确认实际移动、接近目标并停稳后，向 `/delivery/robot_arrived` 发送一次 `true`。

范围限于 ROS 1 Noetic 和 Gazebo Classic 11。里程计来自 Gazebo P3D 的躯干真值。没有无人机、PX4、MAVROS、实机接口、障碍物点云或空地交接接收方。这一轮验证单目标流程，不评估定位、轨迹精度或避障。

## 在 NUC 运行

从仓库根目录以普通用户运行。需要项目现有的 Noetic 编译工作区、`gazebo_ros`、`gazebo_plugins`（P3D）、ROS 1 的 `tf` 和 `rosbag`、Python 3 的 NumPy 和 PyYAML，以及 [关节模块的构建依赖](../lite3_motion/README.md)。系统需要支持非特权用户命名空间、`unshare`、`ip` 和 `flock`。

```bash
# 不启动 ROS 或 Gazebo
bash simulation/lite3_ego/run.sh --test

# 独立的无窗口单目标实验，默认 world 坐标为 (1.20, 0.30, 0.35) m
bash simulation/lite3_ego/run.sh --run
```

脚本在 `/tmp/lidardrone-catkin.*` 中寻找与当前 `src/planner` 一致的 [build_ros1.sh](../../build_ros1.sh) 编译产物。若没有可用工作区，在满足原工程构建依赖后运行 `bash build_ros1.sh`，将它输出的工作区根目录赋给 `EGO_WS`。不需要启动任何飞行节点。

```bash
# 可显式指定已有工作区、证据根目录和本次唯一目标的 x、y
EGO_WS=/tmp/lidardrone-catkin.XXXXXXXX \
RESULTS_DIR="$HOME/lite3-results" \
bash simulation/lite3_ego/run.sh --run 1.20 0.30
```

默认结果根目录为 `${XDG_STATE_HOME:-$HOME/.local/state}/lidardrone/lite3-ego`。每次运行都会打印新建的 `ground.XXXXXXXX` 目录。结果目录应在 `/tmp` 和仓库仿真目录之外。测试用地面目标距场景原点 1 至 3 m，z 固定在躯干规划平面。只实测了上述斜向目标。无参数时显示用法并退出。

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

## 判断和复核

沿用 [项目地面指标](../metrics/proposed.json) 和 [原驱动停稳逻辑](../lite3_motion/MotionPlugin.cc)。实际水平位移至少 0.50 m，停稳时距目标不超过 0.35 m。驱动目标与步态参考均须归零，四足同时接地、无其他接触，三维线速度不超过 0.02 m/s、角速度不超过 0.10 rad/s，连续维持 1 s。停稳前的短暂静止会重新计时。只收到目标、样条结束、速度归零或一条 Bool 均不足以判定通过。

[review.py](review.py) 在录包正常关闭后核对话题发布者、目标次数、样条与原服务器采样、里程计到机体系的速度计算、驱动实际接收、关节反馈和 Gazebo 位移。另从 1 ms 物理记录逐帧复核停稳窗口及反馈先后。成功输出 `LITE3_EGO_PASS` 和 `exit=0`。下列文件都在同一试次目录中。

| 文件 | 用途 |
| --- | --- |
| `ground.bag`、`rosbag.json` | 原始 ROS 消息、发布者、消息数量、阶段与反馈时刻 |
| `bsplines.json`、`planned.csv` | 每次规划的起始时间、次数、节点向量、三维控制点，以及原轨迹服务器实际输出 |
| `odom.csv`、`planner_odom.csv`、`control.csv` | 躯干里程计、平面规划输入、每次跟踪所用时间戳和速度 |
| `truth.csv`、`physics.csv` | 模型真值按 bag 接收时间导出，物理记录按仿真步保存真值、足端、接触、关节位置与力矩 |
| `events.jsonl`、`review.json`、`exit.log` | 调度和反馈顺序、离线结论及退出码 |
| `ego.log`、`tracker.log`、`ground.log`、`gazebo.log` | 原始规划、跟踪、到达与仿真日志 |
| `graph-*.json`、`nodes.txt`、`params.yaml` | 进程和话题归属、原生节点与运行参数 |
| `reproduce.txt`、`task.json`、`*.sha256` | 复现命令、目标配置和输入文件摘要 |

可复制完整结果目录后在副本中离线复核。此命令只读取已有消息并重新导出派生表，不会向 ROS 发布任何内容。

```bash
# 当前目录为结果副本，EGO_WS 指向运行时对应的编译工作区
source "$EGO_WS/devel/setup.bash"
python3 -B -m lite3_ego.review
```

## 本机验证记录

2026-12-16 在 NUC 对默认单目标做了两次独立实跑，均返回 0。最终程序从干净源码导出运行，试次 `ground.rU07HWPG` 录得一个目标、原规划器 4 条连续样条、1,505 个服务器参考和 721 条经驱动确认的跟踪请求。Gazebo 水平位移 1.191 m。仿真时间 18.589 s 开始收步，20.280 s 驱动报告停稳，20.296 s 发布 `true`。记录数会随进程调度变化。

原始录包与运行日志保留在本机结果目录，未纳入源码。该次 `ground.bag` 的 SHA-256 为 `f7fab5e1a101527238c3bc3e4adba3db80ff8f70fa2ea703899b3abe3fc59ff3`。
