# 原 controller 的隔离仿真

从仓库根运行。依赖根目录构建说明、[独立通信基线](../README.md) 中的 Noetic、PX4 v1.15.2、Gazebo Classic 11、MAVROS 1.20.1 和 EGM96，以及 gazebo_ros、gazebo_msgs、Python 3.8 的 tf、NumPy 和 PyYAML。话题见 [interfaces.md](interfaces.md)。

```bash
# 可选。复用 bash build_ros1.sh 打印的 devel 父目录，否则每轮自动独立构建
export EGO_WS=/tmp/lidardrone-catkin.XXXXXXXX

# 仅检查就绪，等待操作员超时后非零退出，预期未解锁
bash simulation/launch/run_original.sh

# 旧单障碍对照
bash simulation/launch/run_original.sh --script-start

# 两个完整场景，依次运行
bash simulation/launch/run_original.sh --scene indoor --script-start
bash simulation/launch/run_original.sh --scene outdoor --script-start
```

请只通过上述入口启动。每轮使用独立 PID、网络、用户命名空间和 PX4 工作目录，仅启用 lo，MAVROS 使用 udp://127.0.0.1:14540@127.0.0.1:14557，GCS 为空。入口核对 stock Iris 串口禁用、PX4 版本、工作区 controller、planner/planner 和 msg 源码。退出时命名空间销毁，无需关闭其他 Gazebo 会话。

## 启动与控制权

默认不切模式、不解锁。原两个节点均等待 OFFBOARD 且已解锁。显式 --script-start 时，图、时钟、真值、地图、MAVROS 和跟踪器待机指令就绪后先等待 4 秒。start_sitl.py 验证隔离环境、目标进程及回环地址，在有限时间内请求 OFFBOARD，确认实际状态后才请求普通解锁。记录服务应答和最终状态。该模块没有发布器，不模拟实验室遥控器通道，不绕过 PX4 检查。

original.launch 按原 /waypoints 格式提供配置。offb_NAV 原生起飞、调度并发布目标，EGO 规划，traj_server 输出位置指令，cxr_egoctrl_v1 跟踪并向 MAVROS 发布原始设定值。保留 invalid 尾项及远离终点的占位坐标，避免单点任务到达后立即耗尽列表。未修复原 getNextNavGoal 耗尽时缺少返回值的问题。tty_input.py 仅提供独立终端，无键盘注入。不会运行第二步任务脚本、实机入口、传感器定位或地面机器人。

## 场景与判据

两轮均取 A 的 JSON 和 world，种子 42。prepare_scene.py 在结果目录校验碰撞箱、添加 stock Iris、按出生点和朝向生成装配世界，把配送点写入原调度参数。室内目标 (9,0,1.5) m，室外 (24,0,1.5) m。几何探针折点不参与调度。飞行前和飞行期间核对 Gazebo 所有具名障碍的位置及方向。地面不计入箱体净空。

EGO 水平地图以零为中心，范围为 X ±25、Y ±10、Z −0.01 至 6.99 m。旧地图无法覆盖室内东墙和室外终点。每轮先按 0.6 m 水平边界余量检查。局部更新半范围 (9,7,6.5) m，覆盖沿 X 方向 8 m 规划视距和最高 6 m 箱体。地图分辨率 0.1 m，XY 膨胀 0.59 m 向上取整为 6 格，Z 为 1 格。

室内逐箱保留全部 47,680 个体素中心。室外全量 260,000 点首轮在中段出现更新超时，改为在同一网格上按 (3,3,2) 步长取样，每轴强制保留首末格，共 17,341 点。按轴检查膨胀后索引并集与完整箱体一致。局部更新边界裁剪仍可能影响最外围体素。约每 0.5 秒墙钟发送一次缓存点云，map.jsonl 从 EGO 膨胀地图核对各障碍水平范围内巡航高度附近的占据，并记录位置和接收样本年龄。所有障碍须在沿途地图中出现。max_publish_s 仅测发布调用，age_s 为最近地图接收至检查的墙钟差，两者都不代表完整端到端时延。

场景飞行前冻结 metrics/proposed.json。首次确认 OFFBOARD 已解锁的 /clock 为起点，限时 120 秒，到达三维误差 ≤0.35 m 且连续保持 ≥1 秒。实际和计划采样中心至各轴对齐箱体的有符号距离减 0.35 m 球半径后须 ≥0.20 m。轨迹间隔 ≤0.5 秒，配对时间差 ≤0.10 秒。不保证采样间的连续净空。旧单障碍继续使用原单调墙钟、45 秒判据及独立兼容回放。

## 证据与回放

Results 打印本轮目录，默认位于 ~/.local/state/lidardrone/integration.*。请使用本轮具体目录。旧单障碍无 manifest。新场景保存 scene.json、源世界及装配世界、控制器与规划器 launch 快照、阈值、manifest.json、源码及二进制摘要、graph.json 和各进程日志。revision 为基准 Git 提交，未提交的 D 组文件另见 sources.sha256。events.jsonl 保存观察循环采到的目标、样条、规划及跟踪消息、调用者、采集时间和原始时间戳。Gazebo ModelStates 无源时间戳，按转发时 /clock 计时。commands.csv 另存模式、掩码及速度，速度仅在掩码启用时有效。preflight.csv 是等待启动的墙钟记录。

actual.csv、planned.csv 分别为 Gazebo 真值和规划指令采样。result.json 记录启动应答、各来源计数、最小净空、到达误差和失败原因。新场景还记录每个障碍的独立净空。失败轮次也保留，不计为通过。

```bash
python3 -B simulation/metrics/replay.py --original <单障碍结果目录>
python3 -B simulation/metrics/replay.py --config simulation/metrics/proposed.json <室内结果目录> <室外结果目录>
```

替换尖括号及内容后运行。通过条件包括实际目标和跟踪指令的来源验证，以及离线回放通过。本关只验证真值和已知障碍条件下的到达保持。

## 室内带动力 Iris 同机旁路验收

从仓库根运行，另需 Noetic rosbag、gazebo_plugins、tf2_ros 及 [C 的传感器依赖](../sensors/FAST_LIO.md)。默认自动构建。复用时 EGO_WS 必须是 build_ros1.sh 生成的匹配临时工作区。每轮保留约 0.4 GB 的录包，另需日志空间。串行执行。

```bash
unset EGO_WS
bash simulation/launch/run_original.sh --scene indoor --shadow-lio --script-start
# 已有匹配工作区时可改用以下命令，路径取本机构建输出
EGO_WS=/tmp/lidardrone-catkin.PZO9VWJI bash simulation/launch/run_original.sh --scene indoor --shadow-lio --script-start
```

仅上述室内显式启动组合可启用旁路。无参数仍为未解锁检查。网络只有回环，PID 和挂载隔离，编译时 FAST-LIO 的 Log 在私有命名空间绑定至本轮 debug。检查 PX4 版本、串口禁用、四个电机插件、工作区源码和程序路径。mount_shadow.py 在本轮 assembled.world 内展开原 Iris，向同一 base_link 加入 [C 装配](../sensors/IRIS.md) 的两只传感器并加入 P3D 评估插件。保留动力、惯量和飞控传感器，不添加载荷质量。落稳等待 1.5 仿真秒，再启动旁路，首帧里程计超时则终止启动。控制仍使用 Gazebo 真值及已知几何。

### 观测模型和坐标

Classic block_laser 在此环境将量程投到相邻角的中点，末列和末行钳位。180×33 网格首行实测 −24.21875°，SDF 首行为 −25°。ray_grid.py 从本轮 SDF 读取分辨率为 1 的射线角，逐帧检查输入单位方向与上述模式相差小于 1e-5，按原顺序和量程投回含端点的角网格，保留原始消息头。不匹配即拒收，无真值输入。离线逐帧要求时间戳集合相等、量程最大差小于 1e-5 m。原始和重投影数据均可复查。C 的 timed.py 仅组合间隔 45–55 ms 的两次实际曝光，保留实测时间差。该模拟不代表 MID-360 扫描、噪声或标定精度。以实测时间戳计算频率。

起点水平朝 +X，落稳机体中心预设 world 坐标 (0,0,0.054) m，依据机体碰撞盒半高 0.055 m 和接触余量 0.001 m。起飞前一秒逐样本检查位置 0.015 m、航向 0.5° 内。IMU 和雷达相对机体分别为 (0,0,0.02)、(0.05,0,0.30) m，均同轴，固定雷达到 IMU 平移 (0.05,0,0.28) m。camera_init 到 world 旋转恒等、平移 (0,0,0.074) m。注册点可加此平移。估计机体位置为该平移加原生 body 位置，再减去估计姿态旋转后的 IMU 杆臂。不用轨迹拟合。FCU 的 map 和 world 按同向 ENU 仅记录数值差，原点和漂移独立，不能作为固定外参。

### 复查

以 Results 输出目录为 RUN。检查 result.json 的真实调用者计数、graph.json、planned.csv、actual.csv、events.jsonl、manifest.json、replay.json。另有 shadow.bag、shadow.sha256、lio_*.yaml、resources.csv、shadow_aligned.csv 和 shadow_result.json。重新分析可复制到新目录以保留首次结果。

```bash
RUN=$HOME/.local/state/lidardrone/integration.1sIjiY1P
python3 -B simulation/metrics/replay.py --config "$RUN/thresholds.json" "$RUN"
source /opt/ros/noetic/setup.bash
copy=$(mktemp -d)
cp -a "$RUN/." "$copy/"
/usr/bin/python3 -B simulation/adapters/score_shadow.py "$copy"
```

入口要求控制器、E 回放、旁路位姿与流检查均通过。独立阈值见 [shadow_limits.json](shadow_limits.json)，每轮启动前复制。以任务起止仿真时间为窗，逐流检查有限值、单调性、首尾覆盖和最大间隔，时间戳最多领先录包仿真时钟 12 ms。里程计和注册云最大间隔各 160 ms，里程计最大年龄 200 ms，IMU 间隔 20 ms，实时因子至少 0.70。逐估计时刻插值 P3D 真值，航向展开后插值并折回最短角差。全程三维位置 RMSE/峰值上限 0.10/0.20 m，高度 RMSE 0.06 m，航向 RMSE/峰值 3°/6°。另报发目标前、跟踪、最后一秒的分段统计。resources.csv 约每 0.5 墙钟秒采样，cores 为任务窗口内进程 CPU 秒增量除以墙钟秒，RSS 为采样峰值。

原 laserMapping.cpp 发布里程计时没有填充线速度。仅作诊断，按机体位置相邻帧差除以实际时间差，与区间中点插值的导航真值速度比较，后者由机体系 twist 旋转回 world，使用 ModelStates 转发时刻。速度 RMSE/峰值阈值 0.20/0.60 m/s，单独报告 velocity_diagnostic_pass。差分有延迟，不能证明原生速度可用，switch_ready 始终为 false。

### 本机记录

首次 7sJKI7Tb 缺少雷达输出，补全 Gazebo 环境并加入首帧检查。gsJ6ZEYy 原始投影位置 RMSE 0.145 m，OlQfeYp3 降低陀螺协方差后仍为 0.131 m，两轮均失败。恢复 C 默认参数，加入上述量程重投影，未放宽误差门限。qymoId5m 和 1sIjiY1P 均通过 E 和旁路位姿检查，位置 RMSE 0.0344、0.0359 m。后一轮增加录包量程一致性检查，754 对最大差 9.87e-7 m，首行静止地面中位高度由 0.01038 m 变为约 0 m。所有目录名均带 integration. 前缀，位于本机状态目录，未打包。

## 室内实机数据链路复现，地面未解锁融合检查

```bash
EGO_WS=/tmp/lidardrone-catkin.PZO9VWJI bash simulation/launch/run_original.sh --scene indoor --fusion-check
```

可去掉 EGO_WS 让入口独立构建。该组合拒绝 --script-start，不运行 observe.py 或操作员启动逻辑，沿用旁路的私有网络、PID、挂载、动力 Iris、传感器、扫描时序和安装位置。原控制器可能在待机阶段发送设定值，验收要求 MAVROS 全程未解锁。A 的室内坐标仅供仿真。未验证起飞、到达、运动中的估计器延迟和地图可用性。

原 FAST-LIO 的 /Odometry 和 /cloud_registered 分别重映射到 /delivery_sim/lio/odom 和 /delivery_sim/lio/cloud，原样输入 EGO，原生线速度保持零。原 lidar_to_mavros 订阅同一里程计，逐次复制 pose，约 30 Hz 重发最近值，使用发布时 ROS 时间，frame_id 为空。MAVROS vision_pose 接收该 PoseStamped，按本地 ENU 约定处理。静止初始 camera_init 与 world 同轴，原点在落稳 IMU，约高于地面 0.074 m。保留桥接原生局部坐标，不加真值平移或杆臂补偿。PX4 局部 map 原点独立。MAVROS local_position/pose 回到 offb_NAV，local_position/odom 回到 cxr_egoctrl_v1。保留原 offb_NAV 的旧 velocity 订阅，本版 MAVROS 只有 velocity_local 和 velocity_body，旧话题无发布者，源码中 local_vel 仅赋值未读取。没有补速。P3D 真值只录包，未发布已知障碍云或导航真值。

首个 LIO 输出后在本轮 sitl 目录用 PX4 v1.15.2 的 px4-param 将 EKF2_EV_CTRL 从本机默认 15 设为 3，选择水平位置和垂直位置两位，因桥接只输出位姿且本检查不验证外部航向。启动早期可能经过默认配置。保留 GPS 和气压计融合。参数回读见 params.log，未修改固件或硬件参数。稳定等待后连续三次采集 px4-listener 输出，要求主实例为 0，cs_ev_pos 和 cs_ev_hgt 成立，cs_ev_vel 关闭，两个 aid source 均 fused、无创新拒绝，最近融合时间推进且距状态时间小于 350 ms。

查看 Results 目录的 fusion_graph.json、binaries.sha256、shadow.bag、estimator_* 和 result.json。最后五仿真秒要求源和桥接等连续流覆盖超过 4.5 秒、最大间隔小于 250 ms、最大年龄小于 350 ms。逐条按序列化位姿匹配不晚于桥接时间的源，最大时间差小于 350 ms。入口成功仅证明静止时有实际融合。cnSGHlyf 首轮离线跨消息类比较失败，保留原记录。rwxwW37B 改用序列化比较并增加主实例检查后通过。

## 室内实机链路首米检查

```bash
EGO_WS=/tmp/lidardrone-catkin.PZO9VWJI bash simulation/launch/run_original.sh --scene indoor --fusion-move --script-start
```

仅上述显式组合允许在隔离 SITL 内启动。先完成地面融合检查并保存 stationary.json、shadow.bag。随后另录 moving.bag，原 observe.py 切换为评估模式，不创建真值、已知云发布者。原控制器、桥接、原生零速度、EGO 和传感器链路沿用地面检查。机载导航不消费 Gazebo 真值，地图检查用场景几何独立核验。原 EGO 的 world 标记沿用原实现，输入仍是 camera_init 数值，不做真值平移。估计器局部坐标原点、杆臂和延迟可能造成差异。比较的是控制链实际收到的最新两路值，不拟合偏移。

移动模式单独复制 PX4 rcS 到本轮 sitl/vision.rcS，在加载 px4-rc.params 后、EKF2 启动前设 EKF2_EV_CTRL=3 和 EKF2_HGT_REF=3，回读见 params.log 和 height.log。PX4 v1.15.2 src/modules/ekf2/module.yaml 定义高度参考 3 为视觉，要求重启。仅用于平坦室内模拟，GPS 和气压融合仍可用。地面独立入口保持原配置。

continuity.jsonl 记录仿真时间、两路位置、航向差、里程计/注册云/FCU 里程计/位姿年龄及首障碍近面回波。静止观察超过 3 仿真秒，起始两路位置模长各小于 0.20 m。全程要求位置差小于 0.20 m、航向差小于 6°、FCU 两种位置输出相差小于 0.10 m、数据年龄小于 350 ms。fusion_live.jsonl 约每 0.65 墙钟秒检查主实例、水平和高度融合成功且最近融合时间推进。启动前与首米终点要求 0.5 秒内至少一帧有 5 个以上首障碍近面回波，0.75 秒内 EGO 飞行高度占据体素覆盖该障碍，见 map.jsonl。其 received_after_previous_send_s 在本模式仅表示距前一次地图检查的墙钟差，首行无意义。保留原净空和来源检查。仅当原目标、样条、跟踪速度和真实 x 到达 1 m 且融合与地图检查通过才算短测成功，最长 32 仿真秒。结束时销毁隔离进程，不发送返航或降落命令。仅使用本检查 result.json，不能当作 E 的完整路线通过记录。

NUC 失败记录均保留。K8HNcSgu 观察器尚未收到首帧，已增加等待。Gf6iCA3u 原高度参考下静止位置差达到 0.2013 m，未解锁。n5GtOzhE 改为启动时视觉高度参考后通过地面检查，收到原目标和两条样条，开始跟踪后在 36.444 仿真秒位置差达到 0.2021 m，提前终止，未通过首米。最后实际 x=0.312 m。对 moving.bag 发目标之后含进程收尾的 19 条 LIO 位置，在对应源时间线性插值 MAVROS local_position/odom，三维差峰值 0.2361 m，需进一步区分 PX4 融合延迟、局部原点及多源偏差。
