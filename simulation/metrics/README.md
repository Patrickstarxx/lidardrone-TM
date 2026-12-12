# 配送仿真离线复核

从仓库根目录运行。仅需 Python 3.8+ 标准库和现有 avoidance 目录。只读取已结束的轮次，无 ROS 连接。结果写到标准输出，请将输出保存到仓库外。

```bash
state=${XDG_STATE_HOME:-$HOME/.local/state}/lidardrone
python3 -B -m unittest discover -s simulation/tests -v
python3 -B simulation/metrics/replay.py --baseline "$state"/phase2-review.*/lidardrone/avoidance.*
python3 -B simulation/metrics/replay.py --original "$state"/integration.*
python3 -B simulation/metrics/replay.py --config simulation/metrics/proposed.json /path/to/manifest-run
```

退出码 0 表示所有指定轮次通过，1 表示至少一轮未通过或证据不足，2 表示参数错误。测试在临时目录合成格式样本，不能作为实验轮次。不要混用三种入口。

* `--baseline` 仅接受无 manifest 的 avoidance.*。调用原 verify.py 复核 result.json、actual.csv、planned.csv。类型固定 truth_known_baseline，控制为 mission.py，未评估原控制器、传感器或地面到达。旧记录缺 end_gap_s 会失败。
* `--original` 适配 D 的 launch/run_original.sh 和 adapters/observe.py v1（无 manifest 的 integration.*）。类型 controller_truth，ground 为 none。需要 result.json 中的 inputs=gazebo_truth+known_box、ready、connected、map_points、tracking_motion、pass、reason、messages、elapsed_s、arrival_error_m、min_clearance_m、planned_min_clearance_m，graph.json 的 publishers/subscribers，binaries.sha256 的两个控制程序路径及散列，commands.csv 的 sim_s,mode,armed,caller,mask,vx,vy,vz 以及 actual.csv、planned.csv。核对图、消息来源计数、跟踪输出、时间、误差、净空和保持。图中命名空间 /delivery_sim，goal 由 offb_NAV 发布，planned 由 trajectory 发布，ego/planning/bspline 由 ego 发布，mavros/state 由 mavros 发布，mavros/setpoint_raw/local 仅由 cxr_egoctrl_v1 发布。保留 preflight.csv 供故障分析。轨迹 elapsed_s 为单调墙钟，commands 的 sim_s 独立检查，禁止直接相减。world 来自观察器约定，旧文件不含逐帧标识、源代码版本或可独立重放的样条终止时刻。散列记录供审计，无法独立证明进程加载的二进制。两种历史入口沿用 avoidance/scene.py 和原 45 s、1 s 保持、0.5 s 采样间隔约定。
* 默认入口是下一版证据约定，遵循 [D 的话题表](../launch/interfaces.md)。需要额外记录文件，当前 v1 观察器不会自动生成。仅在仿真命名空间内采集。原控制真值门使用 controller_truth，传感器全任务使用 sensor_full。ground 独立取 none、mock、moving，全任务必须选后两种之一。mock 不计入 moving。每个目录名为唯一 run_id。启动前固定配置和场景，保存启动命令、版本、种子、二进制、世界文件和参数快照。用 sha256sum 计算文件原始字节的散列。

## 下一版文件约定（暂定）

manifest.json 字段示意，尖括号须替换。可执行示例见 ../tests/test_replay.py。

```json
{
  "schema": 1, "run_id": "<directory>", "type": "controller_truth", "ground": "none",
  "revision": "<40 hex>", "seed": 1, "launch": "<command and args>",
  "world_sha256": "<64 hex>", "config_sha256": "<64 hex>",
  "frame": "world", "clock": "/clock", "start_s": 0,
  "goal": [6,0,1.5], "boxes": [{"center":[3,0.25,2],"size":[1,1.5,4]}],
  "dispatch": "/delivery_sim/offb_NAV", "tracker": "/delivery_sim/cxr_egoctrl_v1",
  "planner": "/delivery_sim/ego"
}
```

* start_s 为实际仿真起点。所有 elapsed_s 为采集 /clock 秒减 start_s。位置均为对齐后的 world ENU 米。result.json 至少记录 pass 布尔值、reason 和末次实际样本 elapsed_s。失败也保留 manifest 和原因。
* actual.csv 记录 /delivery_sim/truth，planned.csv 记录 /delivery_sim/planned。列 elapsed_s,x,y,z，可追加 clearance_m。estimated.csv 同列记录 /delivery_sim/estimated/odom，sensor_full 必需。每轨严格递增。每个计划或估计样本匹配最近实际样本，同距取较早者。输出三维 RMSE、最大误差、匹配数和超时未匹配数。历史基线按 0.10 s 配对，仅供描述。
* graph.json 的 publishers、subscribers 均为绝对话题到节点名数组的映射。另加 nodes 映射，以控制器绝对节点名为键，值含 exe 和 sha256。图中保留 planner 和 tracker 的真实输入订阅。真值门使用 truth、obstacle，实验使用 estimated/odom、estimated/cloud，禁止实验规划与跟踪订阅真值或已知障碍。采集器负责核实外参、估计链路来源、时钟和数据新鲜度，离线记录仅能检查已导出的证据。
* events.jsonl 按时间排序，每行含 elapsed_s、topic、callerid。记录 /delivery_sim/goal（另含 frame=world 和 value 为目标 XYZ）、/delivery_sim/mavros/setpoint_raw/local 的发布来源和时间。sensor_full 还需 /delivery_sim/sensors/points、sensors/imu、estimated/odom、estimated/cloud（后面三项同前缀），每条附 frame，依次为 lidar_link、imu_link、world、world。
* ground 为 mock 或 moving 时，manifest 增加 ground_node，记录 /delivery/robot_arrived 的布尔 value，从 false 至 true，offb_NAV 必须订阅。首次 true 不得早于末段持续进入目标容差的首样本，二者时间差为 handoff_wait_s。moving 还需 ground_model、ground_source=/gazebo/model_states、ground_goal 三维坐标、对应模型的 ground.csv。检查初始点在目标外、位移及到达时刻的最近样本误差。事件仅代表到达，不能证明实物交接或节点已消费。此约定只评到配送保持和到达事件，返程需另行分段。

## 结果与限制

proposed.json 为新协议的建议值，实验前冻结，通过 config_sha256 校验。实际和计划点分别对所有静止轴对齐箱取最小有符号距离，再减机体球半径。箱体 size 为全尺寸。仅检查采样点，不保证连续路径、动态障碍或实际机体净空。场景或机体变化时应预先核定几何和阈值。

输出 schema=1。runs 含身份、配置、证据文件 SHA256、success、reason、missing、metrics。空值或缺项表示未观测。groups 按类型、地面模式、配置和 manifest 除 run_id、start_s、seed 外的字段分组，列出 ids、successes、success_rate。分母为本次传入该组的所有轮次，包括失败。缺失身份单列 unknown。历史记录未必同版本，同组统计只描述传入目录，不代表独立重复实验。勿选择性排除启动失败或重复复制同一轮。
