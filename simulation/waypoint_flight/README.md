# 本地 Gazebo 航点飞行

在 NUC 上用普通用户从 `lidardrone-TM` 工程根目录运行。每次启动都会创建独立的 ROS master、Gazebo Classic、PX4 SITL、MAVROS 和结果目录。无需先启动这些服务。脚本不连接已有仿真或机载飞控，不发送航点、设定值或切点事件。

## 手动复现：工业园区七航点（F05）

这里的「手动」是由你在 NUC 终端逐步发起实验，航点仍由原控制器自动执行。只在本机隔离的 Gazebo Classic / PX4 SITL 中运行，不接实机。不需要另外启动 `roscore`、Gazebo 或 PX4，也不要用 QGroundControl 手动切模式或解锁。

### 1. 在同一个终端准备环境

用普通用户登录 NUC，按下文「运行环境」准备 PX4、MAVROS、工作区及 Gazebo 传输库。以下路径中的 `XXXXXXXX` 换为各自实际的目录后缀；已经构建过则直接复用。先确认两项检查都成功，再进行下一步。

```bash
cd "$HOME/lidardrone-TM"
export EGO_WS=/tmp/lidardrone-catkin.XXXXXXXX
export GZ_TRANSPORT_LIB=/tmp/gz-local-rebuild.XXXXXXXX/patched-lib/libgazebo_transport.so.11
test -r "$EGO_WS/devel/setup.bash" &&
  printf '%s  %s\n' fa787712267fb605d57c6e014c6b768c6fa30b9b2a1b70b7ce8cf6577cc69c84 "$GZ_TRANSPORT_LIB" | sha256sum -c -
```

若 `/tmp` 中的工作区已被清理，运行 `bash build_ros1.sh`，编译成功后将 `EGO_WS` 改成输出中 `Workspace` 后的完整路径。若归档里的库不可用，运行 `bash simulation/grid/transport_fixture/build_local.sh --temporary`，把 `GZ_TRANSPORT_LIB` 改成输出的 `/tmp/gz-local-rebuild.XXXXXXXX/patched-lib/libgazebo_transport.so.11`，重新校验。PX4 和 MAVROS overlay 使用下文的默认路径。

### 2. 先检查，再启动一次飞行

建议先用无窗口入口，和已通过的 F05 试次一致。先执行检查命令：

```bash
bash simulation/waypoint_flight/run.sh --seven --park --full-window --check
```

确认打印 `CHECK_ONLY_PASS` 并正常退出后，再执行飞行命令：

```bash
bash simulation/waypoint_flight/run.sh --seven --park --full-window --script-start
```

两条命令分别创建新实例。第二条会重新预检，只有通过后才在本次 SITL 中请求 OFFBOARD 和解锁。不要加 `--baro*`、`--park-native` 或 `--park-quick200`，它们是不同的对照配置。

如果想看本次飞行的 Gazebo 窗口，在 NUC 的本地 X11 终端完成第 1 步后，**用下面两条替代上面两条**。第一条同样通过后才执行第二条。不要另外运行 `simulation/industrial_park/run.sh gui`，它开的不是飞行实例。

```bash
bash simulation/waypoint_flight/run.sh --seven --park --full-window --gui --check
bash simulation/waypoint_flight/run.sh --seven --park --full-window --gui --script-start
```

### 3. 查结果

保留飞行命令打印的 `Results:` 路径，不要拿检查实例的路径当飞行结果。飞行命令正常退出且打印 `FLIGHT_PASS` 表示原控制链完成了七个航点；`CHECK_ONLY_PASS` 只表示未解锁检查通过。仓库的验收范围是系统跑通，不包含导航定位精度、Lite3 联动或实机。

```bash
# 把引号内改为飞行终端 Results: 后的完整路径。
RUN="/替换成当次飞行的结果目录"
grep -n '"result"' "$RUN/review.json"
grep -c ',wypt_reached,' "$RUN/dispatch.csv"  # 顺利完成时输出 7
```

查看 `review.json` 的判定和 `dispatch.csv` 的切点顺序；GUI 试次的起飞截图在 `live/airborne.png`（仅在捕获成功时生成）。如失败，保留 `Results:` 路径并先看 `gate.log`、`px4.log`。若提示另一仿真占用锁，等它退出，不要结束别人的进程。前台运行中可用 `Ctrl+C` 中止本次实验。

## 操作

```bash
cd /home/xxx/lidardrone-TM
bash simulation/waypoint_flight/run.sh
```

无参数等同于 `--check`，保留原先的两点短路线。用 `--seven` 选择原 launch 的完整七点。两种路线默认都只核对来源、链路和原始待命设定值，保持未解锁，关闭本次进程并回读日志。

```bash
cd /home/xxx/lidardrone-TM
bash simulation/waypoint_flight/run.sh --seven
```

只有显式指定 `--script-start` 才会在**全新的独立实例**中请求一次 OFFBOARD，并在 PX4 已进入 OFFBOARD 且预检通过后请求一次正常解锁。以下命令执行七点实飞仿真。去掉 `--seven` 可执行两点短路线。

```bash
cd /home/xxx/lidardrone-TM
bash simulation/waypoint_flight/run.sh --seven --script-start
```

命令格式为 `run.sh [--seven [高度选项] [园区选项] [--full-window [--gui]]] [--check|--script-start]`。窗口选项组合见下文。单次调用不循环发送命令。若状态异常，保留已记录的证据并以非零状态退出。末点后等待 PX4 状态样本覆盖到达事件，关闭本次 SITL 并让记录器写完文件，全程不请求降落、悬停或切出 OFFBOARD。

### 工业园区 v1.1 可选入口

不指定园区选项时沿用原场景。仅在七点入口中选择下列一项。启动器核验 `simulation/industrial_park/SHA256SUMS`、原机体和航点，将机体加入本次结果目录中的独立 world。无需预先启动园区的 GUI 或 server。原始场景文件、98 个静态实例和飞机上的传感器均保持原样。

| 选项 | ODE 步长 | 求解配置 | 对照用途 |
| --- | ---: | --- | --- |
| `--park` | 0.8 ms | 默认 quick | 保留原七点飞行的时间设置，仅切换环境 |
| `--park-native` | 1.0 ms | 默认 quick | 园区文件原有物理设置。本机未解锁检查出现过 PX4 加速度计偏置告警 |
| `--park-quick200` | 0.8 ms | quick，200 次迭代 | 独立的接触求解试验，和默认迭代次数的对照组分开记录 |

园区选项后可加 `--full-window`，例如 `--seven --park --full-window`。只在本次运行内把解锁后的墙钟上限从 320 秒放宽为 600 秒，并相应调整外层进程超时。原 180 仿真秒的任务窗口、原控制器切点条件、连续 OFFBOARD 核查和 PX4 保护保持不变。该选项单独记录在 `park-wall-seconds.txt` 中，仍需显式 `--script-start` 才能切模式、解锁。

以下两次调用使用不同的隔离实例。第一条只做未解锁检查。第二条才允许请求 OFFBOARD 和正常解锁。保留各自的 `Results` 路径。未解锁检查的通过只证明该实例的链路和待命流满足检查条件，解锁前仍须读取新实例的 PX4 状态。

```bash
bash simulation/waypoint_flight/run.sh --seven --baro-delayed --park-quick200
bash simulation/waypoint_flight/run.sh --seven --baro-delayed --park-quick200 --script-start
```

园区采用 ENU，地面原点在起始坪中心。原机体从 (0, 0, 0.2) m、零偏航生成。七点保持原 `map` 坐标。起飞前核查 `clearance.json` 中的标称线段和机体包络，启动后用 `park-ready.json` 和 `park-prearm.json` 比对运行中的模型列表。真值只用于身份核对、记录和离线分析。起点的 EGO 占用状态见 `diagnostics/start_voxel.py`。每条航段的实际运动和高度应从本次录包复核。

```bash
# 按下文“离线复核”设置 ROS 环境及 RUN、OUT 两个路径。
python3 -B simulation/waypoint_flight/diagnostics/park_audit.py "$RUN" "$OUT"
python3 -B simulation/waypoint_flight/diagnostics/park_compare.py "$OUT" "park=$RUN"
# 飞行记录已有原控制器下发的目标时，按航段导出样条、轨迹与对应地图。
python3 -B simulation/waypoint_flight/diagnostics/park_plan.py "$RUN" "$OUT"
# 七点全部到达且已执行 baro_audit.py 时可用。
python3 -B simulation/waypoint_flight/diagnostics/park_plot.py "$OUT" '工业园区七点飞行' "$OUT/park.png"
```

### F05 配置的实时窗口和起飞截图

在 NUC 本机已登录的 X11 图形会话中，保留 F05 的外部视觉高度参考、默认 ODE quick、0.8 ms、七点和原观察窗口。设置下文的 `EGO_WS` 和 `GZ_TRANSPORT_LIB` 后，直接运行以下入口。检查与飞行分别使用全新实例。不要预先另起园区服务端。

```bash
# 预览当前隔离实例并做未解锁检查
bash simulation/waypoint_flight/run.sh --seven --park --full-window --gui --check
# 预览、核对原链路并显式启动本地仿真飞行
bash simulation/waypoint_flight/run.sh --seven --park --full-window --gui --script-start
```

`--gui` 仅支持上面的 F05 参数组合。省略 `--script-start` 仍只检查。需要当前用户的本地 `DISPLAY`、X11 授权文件、合成窗口管理器、`xdpyinfo`、g++、pkg-config 和 Gazebo Classic、Qt5、OGRE、X11、XComposite 开发库。未启用 GUI 时不会编译插件，也不需要 X11。

启用实时窗口且明确要求飞行时，启动脚本在原就绪检查阶段多等一条新的、已连接且未解锁的 MAVROS 状态，记为 `standby_heartbeat`。这样可以错开旧模式心跳与 OFFBOARD 请求的时间。之后照常执行节点、设定值和 PX4 检查，沿用原始录包时间及完整验收条件。

- `live_view/build.sh` 把观察插件和窗口读取程序编译到本次结果目录中的 `live/`。只映射当前显示的 X11 套接字，保留私有网络和设备隔离。服务端仍按 F05 无头启动，在原仿真时钟已推进后，才用同一 Gazebo 传输库启动本次 `gzclient`。不要通过 GUI 暂停、拖拽、重置或干预飞行。
- `park_view.cc` 跟随客户端渲染的机体，仅读取可视模型位姿，仅修改观察相机。`observe.py` 核对同一实例的 PID、命名空间、连接、模型与窗口，`window.cc` 通过 XComposite 读取该客户端窗口的像素。无飞行接口。原始 world、航点、原规划跟踪链和 PX4 检查不随视角变化。
- `live/preview.png` 和 `preview.json` 是未解锁预览。若预览失败，不调用飞行启动程序。飞行时在确认 OFFBOARD、正常解锁并收到原控制器 `TAKEOFF DONE!` 后，保存 `live/airborne.png`、`airborne.json` 和连接记录。`live/frames.csv` 是观察相机采样记录。飞行结果另看 `review.json`、`dispatch.csv`、`gazebo.csv`、`flight.bag` 和 `sitl/log/` 下的 ULog。截图不作到达或精度判据。

### 开顶七点仿真的高度参考

以下选项只用于本机 PX4 v1.15.2 SITL 的私有启动副本。每次只选一项。所有组保留原桥接的完整三维消息，PX4 的 `EKF2_EV_CTRL` 决定参与融合的分量。EGO 仍直接订阅原 FAST-LIO 的里程计和点云。各组 `EKF2_GPS_CTRL=0`、`EKF2_BARO_CTRL=1`，未改传感器、噪声、控制器或航点。

| 高度选项 | EKF2_HGT_REF | EKF2_EV_CTRL | 用途 |
|---|---:|---:|---|
| 不传 | 3 | 3 | 保留原 EV 高度参考与三维位置融合 |
| `--baro` | 0 | 1 | 气压计高度参考，FAST-LIO 仅辅助水平定位 |
| `--baro-delayed` | 0 | 1 | 同上，在首次启动 EKF2 前固定等待 1 秒墙钟时间 |
| `--baro-ref` | 0 | 3 | 对照组，仅改高度参考，仍融合 EV 高度 |
| `--baro-ref-delayed` | 0 | 3 | 对照组，另加相同的启动延时 |

```bash
# 第一条只检查。第二条在全新的隔离 SITL 中启动七点任务。
bash simulation/waypoint_flight/run.sh --seven --baro-delayed
bash simulation/waypoint_flight/run.sh --seven --baro-delayed --script-start
```

延时让 Gazebo 按原模型和物理过程先运行。等待时长固定，不读取机体位置来决定放行。实际启动时间以 ULog 为准。启用气压计选项时，脚本在就绪阶段和正常解锁前读取本次 PX4 的参数、估计器状态和对应融合源。见 `height-profile.txt`、`startup.diff`、`height-ready.json`、`height-prearm.json`、`uorb/`。不解锁检查没有 prearm 记录。所有高度选项沿用原飞行验收条件。

在开顶场景中，如果机体升至墙顶上方，雷达可能短时失去足以构造双曝光的回波。原桥接在收不到新里程计时也可能以新时间戳重复上次位置。诊断时需同时查看射线、FAST-LIO 原始消息和 Gazebo 真值。

## 运行环境

- 本轮验证环境是 Ubuntu 20.04.6、Noetic、Gazebo Classic 11.15.1、PX4 v1.15.2（`4817c0618a1286846116e90c6eb8919efaa013cf`）、项目 MAVROS 1.20.1 overlay、系统 Python 3、NumPy、PyYAML、rosbag 和 pyulog 1.4.0。需要本机可用的非特权用户命名空间及私有挂载。
- 默认 `PX4_DIR=$HOME/PX4-Autopilot`，`MAVROS_OVERLAY_ROOT=$HOME/.local/share/lidardrone/noetic-mavros/root`。可通过 `EGO_WS` 指定本项目 `bash build_ros1.sh` 生成的 `/tmp/lidardrone-catkin.*` 工作区。若目录已清理，重新执行该构建，取输出中 `Workspace` 后的完整路径。脚本比对原包源码且使用原编译节点。
- `GZ_TRANSPORT_LIB` 指向该 NUC 既有的 `/tmp/gz-local-rebuild.*/patched-lib/libgazebo_transport.so.11`。也可用本轮归档中的 `transport/libgazebo_transport.so.11`。原工程构建入口为 `bash simulation/grid/transport_fixture/build_local.sh --temporary`。启动时校验库的 SHA-256，仅供本次 gzserver 和可选的本次 gzclient 使用。未指定工作区或库时，脚本会在这些临时路径中查找。
- 运行输出前缀为 `Results:`。默认写入 `${XDG_STATE_HOME:-$HOME/.local/state}/lidardrone/waypoints.XXXXXXXX`，可用 `RESULTS_DIR` 指定可写目录，勿设在私有挂载会遮蔽的 `/tmp` 下。

## 任务边界与链路

1. 先对原 `controller/wypts_ctrl.launch` 执行 `roslaunch --nodes` 和 `--dump-params`。原文件只有 `offb_NAV`，七项列表写在 `/waypoints`。准备脚本在子进程的私有挂载中把列表块改为 `$(arg waypoints)` 参数入口，保留原节点定义。`chain.launch` 从此入口传入前两个或全部七个 `map` 目标。末点的 Y 从 YAML 整数 `0` 写作 `0.0`，匹配原 C++ 的 XML-RPC 浮点读取，坐标值、姿态和顺序不变。复用 `simulation/launch/original.launch` 中的 `invalid` 尾标记，避开原 getter 在耗尽分支缺少返回值的问题。该标记从不发布。七点时只把标记的 Z 从 1.5 改为 0.0，避免其位置重合末点而触发第二次到达。
2. 原 FAST-LIO → 原 `lidar_to_mavros` → MAVROS 视觉位姿 → PX4。无 GPS 指 EKF 未融合 GNSS。EGO 的里程计和规划点云直接使用原 FAST-LIO 的 `/delivery_sim/lio/odom` 与 `/delivery_sim/lio/cloud`。启动器不启动 `body_cloud.py`，运行图检查会拒绝旧过滤节点或旧的 `/delivery_sim/planner/cloud` 支路。Gazebo 真值只供记录和核对。
3. 原 `offb_NAV` 请求起飞、发出航点和判定到达。原 EGO → `traj_server` → `cxr_egoctrl_v1` → MAVROS 负责跟踪。只有后者中的 `cxr_egoctrl_v1` 发布本地设定值。启动门只读核对独立进程、套接字、ROS 图、待命流和 PX4 原生状态。只向本次 MAVROS 发模式和解锁服务请求。
4. `wypt_reached` 是到达依据，配合 `sent_num` 顺序、实际规划、轨迹跟踪和真值运动核对。原控制器使用自己的三维判据。脚本不另设定位精度、传感器误差或停稳条件。
5. 七点仿真的 EGO 速度参数 `manager/max_vel`、`optimization/max_vel` 和 `bspline/limit_vel` 同步设为 0.25 m/s，解锁后的观察窗口为 180 仿真秒，默认墙钟上限 320 秒。短路线保留 0.85 m/s 和 80 仿真秒、138 墙钟秒。前者源于第三点跟踪未到和第七段仍在执行时旧观察窗口超时。这些值只适用于当前仿真，PX4 原生检查和保护参数不变。

### 七点仿真的时间安排

- 除 `--park-native` 外，七点入口的 Gazebo 世界使用 `max_step_size=0.0008` s 和 `real_time_update_rate=1250` Hz。PX4 插件每 5 个物理步处理一次 SITL 同步，仍为 250 Hz。原 4 ms 步长下，机体在地面时配套 IMU 的初始化采样随启动相位变化明显。1 ms 的对照在本机引起 PX4 加速度计偏置和高度预检告警。以上调整只作用在私有仿真世界，机体 SDF、PX4 参数和 FAST-LIO 融合均保持原状。
- 录包和原始话题先启动。七点模式从仿真时间 5.82 s 起接收第一对完整曝光，保证先记录射线并为订阅者留出连接时间。该时间根据本机启动试验选取。它不依据传感器读数放行，不重写时间戳，不改变 45–55 ms 的原双曝光规则。实际时间见 `pacing.log` 和录包中的消息头。两点模式没有此延时，沿用原 4 ms 步长。
- 默认场景四周有墙，顶部敞开。改用浅下视角后，飞行时地面点可能很少。原控制器的切点反映估计位置，真值高度可能明显不同。请同时查看 `gazebo.csv`、`local-pose.csv`、`review.json` 和原始记录。启动时序不能保证每次飞行都获得相同的真值轨迹。

## 离线复核

成功飞行、只检查和失败分别打印 `FLIGHT_PASS`、`CHECK_ONLY_PASS`、`FAIL`。结果目录中有 `reproduce.sh`（复现当次操作，飞行目录内的命令会显式启动飞行）、`effective-params.yaml`、`waypoints.diff`、`flight.bag`、`sitl/log/*/*.ulg`、`graph-*.json`、`uorb/`、各节点日志、`online.json` 与离线 `review.json`、CSV。

下列命令只读取记录并在指定的运行目录重建 JSON 与 CSV。若需保留原始归档校验值，可在副本中执行。先把 `EGO_WS` 和 `RUN` 设为当前构建目录和需要复核的结果目录。

```bash
source "$EGO_WS/devel/setup.bash"
export PYTHONPATH="${MAVROS_OVERLAY_ROOT:-$HOME/.local/share/lidardrone/noetic-mavros/root}/opt/ros/noetic/lib/python3/dist-packages:$PYTHONPATH"
/usr/bin/python3 -B simulation/waypoint_flight/review.py "$RUN"
```

如有失败，结合 `gate.log`、`px4.log`、`mavros.log`、`controllers.log`、`ego.log` 与 `uorb/` 判定所处环节。启动期内部命令 1001 单列。外部命令按本轮来源、顺序、参数和 ACK 核对，外部 1001 不享受例外。

### 开顶高度对照的离线复核

在上面的 Noetic 环境中把 `RUN` 指向一次已有 `review.json` 的七点飞行。指定独立输出目录，避免改写原始归档。这些诊断不启动 ROS 节点，不改变飞行判据。

```bash
DIAG=simulation/waypoint_flight/diagnostics
OUT=$(mktemp -d)
python3 -B "$DIAG/baro_audit.py" "$RUN" "$OUT"
python3 -B "$DIAG/baro_origin.py" "$RUN" "$OUT"
python3 -B "$DIAG/baro_gap.py" "$RUN" "$OUT"
echo "$OUT"
```

- `waypoints.csv` 将原控制器每次切点与此前最新的本地位置、最近的机体真值、航点目标、轨迹编号和设定值数量关联。保留消息时间，方便复查。录包接收顺序不能还原控制器进程中每个回调的精确时序。
- `height-trace.csv` 和 `height.json` 保留原始高度及各路相对自身起点的升高量。地面基准取进入 OFFBOARD 前 5 秒各自中位数，仅供离线分析。气压计原始海拔与 Gazebo 世界高度采用不同原点。
- `origin.json`、`initialization.csv` 和 `baro-pairs.csv` 使用本版本 PX4 的 NED 符号及时间补偿方式。用 `vehicle_air_data.baro_alt_meter` 与 `estimator_aid_src_baro_hgt.observation` 还原换算偏移，分开查看气压测量、参考原点和本地输出的差别。`baro_origin.py` 也可单独检查未解锁记录。
- `gap.json`、`rays.csv` 和 `timed-frames.csv` 核对最长里程计间隔内的原始回波、有效双曝光及桥接位姿。需先在相同输出目录运行 `baro_audit.py`。

## 传感器位置、近场回波和 EGO 起点

相对 `base_link`，雷达和配套 IMU 都位于 (0, 0, 0.101) m。支架碰撞盒顶面 Z 为 0.053 m，最远角距轴线 0.1098 m，从雷达看最高仰角约 −23.61°。使用 [MID-360 标称垂直视场](https://www.livoxtech.com/cn/mid-360/specs) 的下边界 −7° 后，最低射线在水平 0.391 m 处才降到盒顶高度。保留支架碰撞体和安装位置。

`sensors/motion_world.py` 和 `sensors/timed.py` 共用 `sensors/mid360.py` 的垂直角网格。实际飞行世界为水平 180 列、垂直 33 行，俯仰由 −7° 至 +52°，行间距 1.84375°。ring 为 0 至 32 的仿真行号。这里只对齐垂直视场，未模拟硬件的非重复扫描和物理线号。静态台架单独使用的 `sensors.xml` 保持不变。

先用 `--seven` 做未解锁检查，再用 `--seven --script-start` 飞行。每次把上文的 `RUN` 指向对应结果目录，另外创建输出目录。以下离线程序只读日志，不接入飞行控制。

```bash
DIAG=simulation/waypoint_flight/diagnostics
CHECK_DIR=$(mktemp -d "$HOME/lidar-check.XXXXXXXX")
python3 -B "$DIAG/start_voxel.py" "$RUN" "$CHECK_DIR/flight"
python3 -B "$DIAG/audit_timed.py" "$RUN" "$CHECK_DIR/flight"
python3 -B "$DIAG/geometry.py" "$RUN" "$CHECK_DIR/flight"
python3 -B "$DIAG/verify_ranges.py" "$RUN" "$CHECK_DIR/flight"
```

- `start-voxel.json` 回读 EGO 发布的膨胀栅格，跳过无数据的空图，按原地图原点和分辨率检查最近一条里程计的位置、名义起飞点以及首段 B 样条的起点。地图消息无有效时间戳，采用录包接收时间。首个航点前后的两张图和首条有效轨迹可交叉复查。
- `timed.json` 和 `rings.csv` 对照每一帧的两次原始曝光，核对坐标、行号和时间偏移。缺失曝光会报错。
- `geometry.json`、`measured.json`、`range-pairs.json` 对照实际加载世界、运行时安装变换、原始点云与射线校正点云。0.25 m 只用于离线分组，飞行链路没有使用该距离剔点。

下列命令用独立静态 Gazebo 副本对照旧视场与新视场。给本轮的世界文件时，两份副本保留相同雷达安装和全部碰撞体，只改变垂直角范围，各采 20 帧。无飞控、无电机、无模式命令。与航点脚本共用互斥锁，需等当次仿真退出后再运行。历史 ±25° 世界仍对应原先的七组诊断。

```bash
bash "$DIAG/probe.sh" "$RUN/assembled.world" "$CHECK_DIR/static"
```
