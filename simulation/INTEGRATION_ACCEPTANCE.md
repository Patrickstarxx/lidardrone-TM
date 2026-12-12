# 原 controller 室内外仿真验收

本页是下一关的验收合同，不表示室内外飞行已经通过。室内外世界已经单独加载；原 `offb_NAV` 和 `cxr_egoctrl_v1` 已在旧单障碍世界中独立通过真值闭环。新版只扩展仿真装配和验收，不改原调度与跟踪源码。

## 已通过的回归入口

以下命令从仓库根目录运行，全部针对本地隔离仿真；不连接实机。

```bash
bash build_ros1.sh
bash simulation/check_sitl.sh
bash simulation/worlds/check.sh
bash simulation/sensors/smoke.sh --camera
bash simulation/launch/run_original.sh
bash simulation/launch/run_original.sh --script-start
/usr/bin/python3 -B -m unittest discover -s simulation/tests -v
```

- `run_original.sh` 不带参数时只做未解锁的就绪检查；当前实现等待操作员启动超时会非零退出。这样不能算飞行失败，更不能算闭环通过。显式 `--script-start` 仅在隔离的 SITL 内切换飞行模式并解锁；航点、轨迹与跟踪设定值仍由原节点生成。该入口目前只载入旧单障碍世界。
- 可用 `EGO_WS` 复用同一份已验证源码生成的工作区；不要把临时工作区路径写成团队依赖。仿真日志留在用户状态目录，不打包进仓库。
- 旧单障碍原 controller 数据可用 `python3 -B simulation/metrics/replay.py --original <结果目录>` 复核。多障碍新数据不能沿用这个固定几何的兼容模式；采用 [指标清单和证据格式](metrics/README.md)。

## 新关卡：用各自清单驱动原 controller

| 场景 | 版本化输入 | 起飞后参考起点（米） | 配送航点（米） | 固体障碍数 |
|---|---|---|---|---|
| 室内 | [indoor.json](worlds/indoor.json)、[indoor.world](worlds/indoor.world) | (0, 0, 1.5) | (9, 0, 1.5) | 6 |
| 室外 | [outdoor.json](worlds/outdoor.json)、[outdoor.world](worlds/outdoor.world) | (0, 0, 1.5) | (24, 0, 1.5) | 4 |

两个场景都按 ENU 世界坐标定义，随机种子 42。地面单列，不能和空中障碍数组混为一谈。当前关卡使用 stock Iris 和 Gazebo 真值＋已知障碍；不会等待实机动力学数据，也不算传感器或空地协同试验。

1. **场景清单是唯一输入。** 场景选择同时决定世界文件、出生点、原 controller 航点配置、以全部障碍生成的点云，以及录制与回放的净空几何。启动时检查仿真内所有具名障碍位置；不要只检查 `parcel_block`。保持原 controller 消费原生航点参数的方式，不从适配脚本直接发布飞行航点或设定值。
2. **先复查规划地图覆盖。** 旧 `simulation/avoidance/ego.launch` 的地图长 20 m，不能假定它覆盖室外的 24 m 航点和完整绕行区域。按两套场景核对地图原点、边界和局部更新区域；如果终点出地图，先修场景的规划配置，不调低验收条件。
3. **保留发布来源和到达证据。** 每轮记录原 `offb_NAV` 出的航点、EGO 样条、原 `cxr_egoctrl_v1` 到 MAVROS 的设定值，以及 Gazebo 真值。存场景清单版本或哈希、启动应答、节点图、规划/实际轨迹、原始时间戳及失败原因。用同一份场景清单和时钟口径复核，明确采样净空的机体近似；室内外时限和阈值在运行前固定，不从结果倒推。
4. **分别报告。** 两个场景各自复跑并通过才叫本关通过。之后另开实机模型、FAST-LIO、视觉识别和地面端到达环节；不要把这关的数据当成完整配送实验。

## 改动边界

编排、场景参数及适配留在 `simulation/`；保留现有实机入口、控制器和之前的单障碍回归入口。B 模型仍由外部交付。不要因仿真不通过替换任务状态机、绕过安全检查或让脚本直接飞航点。

## 开跑前的静态地图检查

`check_scene_bounds.py` 按本仓库 EGO `grid_map.cpp` 的固定原点（水平轴居中，Z 从 ground height 往上）检查两份清单。旧仿真参数 20 × 12 × 6 m 不是从出生点往前延伸 20 m，而是 X ∈ (−10, 10)；室内目标在范围内，但东墙不全覆盖，室外目标则直接出界。给现有清单留 0.6 m 水平边界余量，50 × 20 × 7 m 可通过这一静态检查：

```bash
python3 -B simulation/check_scene_bounds.py simulation/worlds/{indoor,outdoor}.json --map-size 50 20 7 --xy-padding 0.6
```

这组尺寸是几何候选，尚未用于飞行，不替代实际启动后的点云覆盖、局部更新范围或内存核验。边界余量也不是飞行净空。检查故意不把独立的地面几何算作空中障碍。

## 全障碍点云离线准备

`simulation/known_obstacles.py` 按清单逐箱生成确定性的占据体素中心，出点都在各箱内部，地面不混入障碍。它不启动 ROS，也不模拟 LiDAR、逐点时间、噪声或遮挡，仅为「真值定位＋已知障碍」对照组提供数据。默认最大间距 0.1 m；修改采样间距要记入结果且验证薄墙未漏。

```bash
python3 -B simulation/known_obstacles.py simulation/worlds/indoor.json
python3 -B simulation/known_obstacles.py simulation/worlds/outdoor.json
```

默认打印各箱点数、总数和清单 SHA-256；`--csv` 可输出世界系 XYZ。仿真适配可导入 `load_boxes` 和 `iter_xyz`，将生成结果缓存并在隔离 ROS 图发布到已知障碍话题。不要在控制周期重复生成全量点云；实际地图更新时核对频率与处理时延，尤其是室外场景。该工具尚未接入启动脚本。
