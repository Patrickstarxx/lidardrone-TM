# 室内合成仓库：网格数据离线核验

**仅离线数据，未接入任务入口，禁止直接作为可执行任务。** 在仓库根目录，使用 ROS Noetic 环境：

```bash
source /opt/ros/noetic/setup.bash
python3 -B simulation/grid/check.py --offline-wide
python3 -B simulation/grid/test_check.py
```

检查器从 `launch/original.launch` 提取单个 `/waypoints` 参数标签，仅在内存中用 `wide.yaml` 替换其内容，经 ROS Noetic XmlLoader 和 XML-RPC 往返，检查字段、浮点类型、四元数、顺序和尾标记。只读取原参数格式，未执行 C++ 节点或开 ROS master。临时目录用已有 prepare_scene.py 组装室内 wide，检查源场景中 6 个障碍与地板碰撞盒。无控制发布者，不更改任何默认入口或模型。结果见 audit.json，`offline_pass` 只适用于该参数解析及标称几何，不是 `flight_ready`。

## 标称几何

world ENU，单位 m，起始 (0,0,1.5)，全程标称 z=1.5。六段共 12.6 m；三条横线，不含返回或降落。每段仅一个轴变动，取线段各坐标区间与各盒区间距离的二范数，减 0.35 m 包络球半径；要求 ≥0.20 m。最小值包含地面，不代表规划曲线、实际跟踪、定位偏差或动态净空。

|段|终点 (x,y)|净空 m|
|---|---|---:|
|1|(0,-0.7)|1.150|
|2|(3.5,-0.7)|0.650|
|3|(3.5,0)|0.930625|
|4|(0,0)|1.150|
|5|(0,0.7)|1.150|
|6|(3.5,0.7)|1.150|

## 原逻辑和阻断项

- `src/controller/src/offb_NAV.cpp` 的 getNextNavGoal 首次读取并缓存全局数组；按索引逐次读取，位置/姿态为 double。首次 PRESET **阻塞 5 秒**；正常预设路径随后在 20 Hz 循环按本地位姿三维距离 ≤0.20 m 自动切换，不检查停稳。R 键是非阻塞轮询，但对应手动推进分支被注释。任务端没有可靠的完整路线结束或停留通知。单个到点日志不是停稳证据。
- 原模板末项 `invalid` 保持不变，按 frame_id 被排除在六个合法点之外。它只抑制一次发布，仍可被再次判断到达；若继续读取，原函数末尾没有有效返回值。**尾标记的位置不是安全保障**，不能以读空或节点退出作为成功。
- 后续调度前必须独立验证：有能先于越界读取阻断执行的外部仿真监视与安全冻结机制，覆盖延迟、漏帧、异常顺序及超时，不能注入控制或修改原 controller；否则停留在离线阶段。现有 observe.py 只接受单目标，不能直接复用。逐段需区分实际发布、切点、最终到达及连续停稳，监测完整性与实际净空。
- 仅限 wide 合成仓库，不适用于默认室内布局。将来须另核对隔离仿真链、模型包络、传感器和定位参考；原模板含 truth 重映射，不能作为定位入口。真值只用于评估。不得将数据文件放入默认启动或直接覆盖原参数。本目录没有可执行飞行入口。

## 只读监视器：仅验合成事件，不启动仿真

```bash
python3 -B simulation/grid/test_monitor.py
python3 -B simulation/grid/test_monitor.py --report
```

`monitor.py` 没有 ROS、系统信号、目标发布或执行入口。输入是调用方提供的**有序**合成记录，不是线上订阅。每次 tick 包含仿真与单调墙钟纳秒、真值位置和速度、本地位姿、FAST-LIO 位置（均含原采样时间）、发布者表、这一拍的**全部**目标事件、有源轨迹 ID/时间/完成和跟踪状态。watchdog 可独立接收墙钟。数据来源身份、轨迹完成和跟踪状态在本测试里都是模拟字段；不能证明真实 ROS 图、融合来源或在线时延。先运行上节离线校验确认 wide 文件与几何一致。

- 逐条比对 /delivery_sim/goal 的调用方和唯一发布者表 /delivery_sim/offb_NAV，world、单位四元数、目标顺序与位置（差 <1 mm）。每次切换要求有上点本地 3D 误差 ≤0.20 m 的记录。每段记录真值采样净空（含地板），不保证两样本间的连续净空；不使用真值驱动任何动作。
- 仿真时钟、真值、本地位姿、LIO 最大间隔分别 40/30/150/160 ms（取自 shadow_limits.json），记录不许来自未来。诊断自定：墙钟停滞 500 ms、目标年龄 100 ms、首目标 10 s、中间单段 30 s、到点后 500 ms 未切点均为异常；总时限 120 s。时间门槛只用于识别缺失证据，不是调度保证。
- 末段必须观测到本地到点；相同轨迹、完成且跟踪有效，真值距终点 ≤0.35 m、速度模 ≤0.10 m/s 持续 3 s，按真值采样时间计时。末段另检查真值或本地位姿接近 invalid 的 0.35 m 邻域。freeze(reason) 仅记录意图，永远返回 dry_run=true、still_stopped=false；即使满足停稳条件也只是合成候选。synthetic.json 包括正常流和 21 条故障流，不是飞行数据。

### 为什么必须继续阻断

观测者与控制器之间没有执行先后屏障。例如控制器本次循环读到 invalid 且未发布该项，下一轮就可能按本地位姿再次取点。监视器没有这次内部读取的消息；即使有相关位姿，消息延迟或进程失调度超过标称 50 ms 就可能在下一次内部读取之后才处理。模拟器冻结回执也只证明服务端状态，不能撤销已排队的回调或保证控制进程停在某条语句之前。故无法用异步回调、较远的尾坐标或一次较短的冻结耗时作不越界证明。

如需继续，需先明确同意改变仿真外围运行方式并单独验收：可选隔离的确定性单步调度与同步读边界屏障，要求在读越界前就阻塞，不能以事后通知替代；或保持当前所有入口不变，只验离线数据与终端前的截断记录，不宣称完整结束。如不能证明同步屏障有效，仍不运行完整任务。这里未实现任何调度拦截，也未改动原 controller。

## 后续补充：仅仿真副本末端保护单元测试

前文的越界风险仍适用于**原始入口**。这里仅在私有临时目录生成带保护的 C++ 副本，尚未接入任何运行入口。仓库根目录下执行（将参考路径换成本机实际二进制，该文件只用于前后哈希对照）：

```bash
source /opt/ros/noetic/setup.bash
python3 -B simulation/grid/terminal_guard.py --simulation-unit-only \
  --reference-binary /tmp/lidardrone-catkin.PZO9VWJI/devel/lib/controller/offb_NAV
```

无参数直接退出 2，不构建。脚本先核对原 offb_NAV.cpp、wide.yaml 的精确 SHA-256，再产生仅改 getNextNavGoal 的副本；首次读到 invalid 或索引耗尽时缓存无效结果并锁定，之后立即返还该结果，不再查询参数或推进索引。按原逻辑，invalid 不作为新目标发布。没有修改阈值、任务状态、控制输出、原源码、默认二进制或启动配置。每次输出独立的 /tmp/grid-terminal-* 目录，含 offb_NAV.cpp、guard.diff、report.json 及两组 reader.inc、compiler.log、unit。

单元测试精确截取读入函数，用真实 Noetic PoseStamped、rostime、XmlRpcValue 和本地替身参数读取接口，不链接 roscpp 或启动节点。原版仅读取六个有效点；副本在实际六点加原尾项、六点无尾项、空表三种情况下各重复查询末端一万次，校验结果保持相同且参数只读一次。启用 UBSan，副本另强制 -Werror=return-type。曾验证原始读入函数存在缺少返回值的编译警告，副本此警告消失。缺失参数、畸形数据及并发读入不在验收范围；不证明全节点调度、停稳、冻结或飞行，flight_ready 仍为 false。

## 完整副本节点的合成输入验收（无动力，默认关闭）

```bash
bash simulation/grid/private_node.sh --simulation-node-only /tmp/lidardrone-catkin.PZO9VWJI
```

最后一项替换为本机工作区，要求已有消息头文件、参考二进制及本地 Noetic 消息覆盖目录。此入口强制私有网络、PID 和挂载空间，核对仅有回环、命名空间与外层不同。验证原文件、路线和单测副本哈希后，单独编译完整的 offb_NAV.cpp 副本，启用 UBSan，不覆盖工作区；正常退出后移除临时节点可执行文件。未启动 Gazebo、PX4、MAVROS 或硬件。仅使用消息定义；ROS 主站在私有回环，合成夹具提供时钟、状态、离散位姿，订阅 /grid_unit/goal。其它执行接口重映射到无接收端的私有名称；检查图中只有测试夹具、offb_NAV、rosout。

一次实测：六个 world 点按 wide.yaml 顺序各发一次；最终位姿输入 1.5 仿真秒，接着重复尾项位姿 5 仿真秒，日志共 99 次返回 invalid，未产生第七个目标或缺失返回值异常。节点收到测试退出请求后退出码 0，私有空间退出码 0。**这是合成调度输入，不是物理轨迹、实际到达、速度或停稳证据。** 不能据此外推真实定位、整机控制或动力学。该入口不替换默认任务，不改变仿真运行式入口；终端保护并非独立完成信号。输出目录的 result.json、guard.diff、graph_before.json、graph_after.json、node.log、unchanged.log、links、private.ns 和 exit.log 可复核。

## 配送模型静止整合：预检未通过，不能按此启动控制任务

唯一已实测的静置记录为 `/tmp/delivery-check.7txfaGWc`。复核只用保存的日志，不重启仿真。在仓库根目录：

```bash
source /opt/ros/noetic/setup.bash
grid="$PWD/simulation/grid"
cd /tmp/delivery-check.7txfaGWc
sha256sum -c raw.sha256
PYTHONPATH="/home/xxx/.local/lib/python3.8/site-packages:$PYTHONPATH" python3 -B "$grid/alignment.py" sitl/log/*/*.ulg
PYTHONPATH="/home/xxx/.local/lib/python3.8/site-packages:$PYTHONPATH" python3 -B "$grid/stationary.py" offline
```

末行更新 ground.json，**预期非零退出**，不是成功的飞行预检。首次包装器使用临时 HOME，故首次命名空间内评分找不到宿主用户级 pyulog，退出 1；随后在命名空间外直接对同一份原始记录评分。不安装系统包。之后调整了包装器最后的只读评分路径，未为此再次启动仿真。initial-check/ 保存初版评分器与结果。仅静态组装、哈希、SDF 和 launch 解析可在仓库根目录用 `bash simulation/grid/preflight.sh --check-only /tmp/lidardrone-catkin.PZO9VWJI` 复验。不指定不会启用静置采样；静置分支也不启动操作员、控制器或规划器，仅装载参数表及生成保护副本源码。

- 私有 net/pid/mount，只有 lo，禁止串口与 HIL。本机此前单独验收的 19991 配置按精确 SHA-256 复用，不执行外部脚本。临时 rcS 相对原版只增加 HGT_REF=3、GPS_CTRL=0、EV_CTRL=3，保留气压和原偏置。原模型在临时文件里加实际挂点 C 传感器，关闭可选视觉直送；原 FAST-LIO + 原桥接，MAVROS 仅四个允许插件，无控制任务。graph_before/after 为图快照，不是对任意时刻全部客户端的证明。PX4 仅一个视觉里程计实例，143 个位置均匹配桥接输出，静态位置匹配本身不能替代来源证明。
- ULog 无丢包、18 条 actuator_armed 全未解锁，vehicle_status 始终 arming_state=1；无外部 vehicle_command，唯一内部编号 1001 由 PX4 v1.15.2 msg/VehicleCommand.msg:90 定义为云台配置。保留初版命令白名单失败记录，不把这一项改成通过。预检未通过且没有任何跳过预检行为。GNSS 未融合，气压与外部高度有融合记录。末窗 PX4 相对高度绝对值最大 15.26 cm，超出此静态检查 10 cm 的诊断线；真值静置 z 波动 0.055 mm。相对高度最大偏离不等同稳定后常值误差。
- 同一 ULog：alignment.csv 按 estimator_status 与 estimator_states 完全相同的 timestamp_sample 匹配。PX4 1.15.2（4817c061）EKF/ekf_helper.cpp:655–670、EKF/control.cpp:69–74、EKF/ekf.h:243、EKF2.cpp:1783、1801 指明倾斜方差是姿态误差协方差 N/E 对角之和。其平方根从约 10.30° 降至 4.806°；1108 条均未低于 3°，不代表实际倾角。倾斜和航向对准标志均未成立，filter_fault_flags 未报错，姿态及本地位置无效。磁力计 127 条，模长 0.476–0.485 G，原始错误计数 0；数据到达不代表航向成功对准，mag_3d_control.cpp:51–58 同样要求倾斜对准。cs_vehicle_at_rest 没有置位，不能仅根据几何静止代替估计器内部判据。
- EV 在 4.308–9.040 s 的 143 条位置和单位四元数均有效，NED，间隔 28–40 ms，质量门限 0；消息位置及姿态方差为 0，EKF2.cpp:2235–2308 使用各自约 0.01 的方差下限。ev_control.cpp:54–60 还要求缓冲区最新样本及时，仅凭外部到达时间不能证明每次内部条件。ev_pos_control.cpp:51–82 要求 tilt，对 NED 还要求 yaw。未满足时局部观测可能保留 NaN；这不是输入位置 NaN 的证据。全程水平融合 0/154，末窗水平 0/151、高度 151/151。记录只覆盖约 9 秒；不足以断言永久无法对准。下一项待单独确认的诊断仅延长静置观察的仿真时长，不调整原参数，不改模型或控制器。

### 单次延时对照：未取满预定时窗，仍阻断

证据 `/tmp/delivery-check.JBcy6TM2`。预注册 duration45.json，目标 45 仿真秒，观察墙钟上限 145 秒、全流程上限 210 秒。此前 9 秒实验的模型、场景、传感器配置、原 FAST-LIO 和桥接二进制、PX4 脚本与机型、参数、方向、路线等在 baseline.sha256 中逐项复核一致。保持原始验收条件，不改默认文件或解锁状态。私有环境的只读 pyulog 路径已生效。以下复验**不启动仿真**：

```bash
source /opt/ros/noetic/setup.bash
grid="$PWD/simulation/grid"
cd /tmp/delivery-check.JBcy6TM2
sha256sum -c raw.sha256
sha256sum -c baseline.sha256
python3 -B "$grid/compare45.py" .
```

- 观察达到墙钟上限，ROS /clock 0.212–22.940 s 单调前进，ULog 截止 22.972 s，未取满 45 s；9–40 s 窗口只有部分记录，40–45 s 窗口没有数据。不能称完成 45 s 对照，也不能外推出稳定后的表现。退出码 1；节点已清理。
- 2849 条主滤波时间对齐记录，倾斜不确定度最低且末值 3.03464°，仍未低于 3°；无 tilt/yaw 对准或水平融合。视觉输入 561/561 匹配，水平 0/571，末五秒高度融合 150/150。比较脚本的各个 first 时间是相应日志流里首次记录的时间；话题以不同频率记录，不能据此反推接收与融合事件的严格先后。
- MAVROS 局部 z 的绝对峰值：0–9 s 启动阶段 1.018 m，9 s 至结束 0.0596 m，最后可观测 5 s 为 0.0517 m；后两个高度窗口达标不意味系统通过。末段水平估计约 (1.98,5.32) m，真值各水平轴波动不到 0.11 mm。12.004 s 起 MAVROS 有 11 次短暂断连，不能当作持续连通。ULog 无丢包，46 条 actuator_armed 记录都未解锁，未发现外部命令。未启动控制任务，未重跑。

### 心跳与仿真降速的离线核对（不新增运行或调整参数）

在仓库根目录执行 `source /opt/ros/noetic/setup.bash`，再执行 `python3 -B simulation/grid/timing.py /tmp/delivery-check.{7txfaGWc,JBcy6TM2}`。该脚本只读两个目录的 bag、ULog、bag.log、mavros.log、rosout.log 和 Gazebo 日志，输出与延时目录 timing.json 可逐字比对。RTF 为仿真秒 / 墙秒；使用同时含两个时间戳的记录计算区间平均，不能还原瞬时资源占用或精确降速起点。

- 首轮早段 RTF 0.897；延时轮 0.216–7.476 仿真秒为 0.913，7.476–12.004 s 过渡段平均 0.314，12.004–23.156 s 超时日志首末间为 0.0875。相邻超时区间 0.0773–0.0982；独立以 VER 重试日志每组首末记录计算为 0.0773–0.0947。两轮均有一次性 Gazebo 队列警告和禁用 command 插件后的版本查询失败，不能把它们当作降速病因。
- 本机 PX4 v1.15.2 mavlink_main.cpp:2175 设 HEARTBEAT 1 Hz，mavlink_stream.cpp 按本地调度时间计，延时轮 connected=true 的 22 个快照仍每仿真秒一个，rosout 明示重新收到心跳；本机 MAVROS px4_config.yaml 的 conn/timeout 为 10.0 秒。后段一仿真秒约 11.4 墙秒，能解释在下个心跳前就判超时。每两个超时之间的首条版本重试与下一条心跳超时相隔约 8.999 墙秒。这是日志相关性证据，不是网络层实际心跳收发时间。
- 录包内 11 次断连均有 HEARTBEAT 超时提示，持续 0.020–0.216 仿真秒，再次连接；录包结束后的 23.156 s 还有一次提示，不能计入已恢复事件。首次断连在 12.004 s，早于 14.596、18.816 s 两次 TIMESYNC 重置。11 个区间内部均有 MAVROS 本地里程计和桥接位姿，10 个区间有 PX4 视觉里程计。PX4 视觉输入最大间隔 40 仿真毫秒；唯一活跃接收遥测实例的数据计数逐次上升，接收丢失、解析错误、收发溢出计数均 0。因此不是整条链持续掉线的表现。ULog 无丢记录不能证明无心跳单包丢失；时间戳边界、缓冲或调度延迟也可能影响个别区间。现有主机 CPU、I/O 和排队延迟证据不足，不能确定降速的具体组件。
- 下一步仅建议增加被动采样：同一时基记录单调墙钟与 /clock、现有入站心跳的源标识与序列/到达时刻、/state、桥接与本地位姿到达时刻；同步记录各仿真进程 CPU、调度等待、RSS、磁盘写入与系统限流/压力计数。对照每次超时前后的心跳序列连续性及墙钟间隔，区分网络丢包、回调排队与仿真时间推进过慢。若没有收发两侧或足够的原始序列证据，只报相关性。此处不调整心跳、超时、仿真参数或观察时限。
