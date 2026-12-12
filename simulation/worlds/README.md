# 配送场景（Gazebo Classic 11）

**仅验证静态几何与无界面加载，未做自主飞行、感知或控制器闭环测试。**
两个 SDF 1.6 文件均可单独加载，Gazebo 世界名为 default。无飞行器、插件、外部模型、ROS 节点或飞行指令。

在仓库根目录执行以下命令。第一项仅需 Python 3.8+ 标准库。第二项包含第一项，另需 Bash、Gazebo Classic 11（gz 和 gzserver）、timeout、ip、unshare 及可用的非特权用户和网络命名空间。

```bash
python3 -B simulation/worlds/worlds.py
bash simulation/worlds/check.sh
```

check.sh 每个场景使用独立 PID 和仅回环网络，检查 SDF、启动 gzserver、读取 delivery_pad 实际模型位姿并核对中心坐标，随后退出命名空间。每个场景限时 25 秒。日志位置由 Logs 行给出。只用回环时可能出现自动选择 127.0.0.1 的提示。

## 坐标和清单

按 [接口 v1](../launch/interfaces.md) 使用 world 局部 ENU，x 东、y 北、z 上，长度单位米。原点在出生标记中心正下方地面，无地理配准。预留模型原点 (0,0,0.2)，偏航 0 rad，参考起点 (0,0,1.5)。模型落地高度和实际外形需集成时另行确认。

| 世界文件 | 清单 | 目标中心 (x,y,z) | 场景 |
| --- | --- | --- | --- |
| [indoor.world](indoor.world) | [indoor.json](indoor.json) | (9,0,1.5) | 四面墙、无顶，两道交错隔断各留 3 m 通道，形成近距遮挡和连续转弯 |
| [outdoor.world](outdoor.world) | [outdoor.json](outdoor.json) | (24,0,1.5) | 40 × 28 m 有限地面，货箱、仓库和两处附属建筑，侧方开阔 |

- JSON 为数据源，修改后执行 `python3 -B simulation/worlds/worlds.py --write` 重新生成两份世界文件。固定 ODE 步长 0.004 s，250 Hz，无风、无动态物体或随机布局，检查脚本指定种子 42。
- floor 与 obstacles 中每个对象均为静态轴对齐实心箱。name 对应 Gazebo 模型名，center_m 为世界中心，size_m 为三轴全长，碰撞与显示几何相同。蓝色 spawn_pad 和绿色 delivery_pad 仅为 1 m 见方的视觉占位，中心 z=0.005 m，无碰撞、无编码，无识别功能。
- 离线检查对清单和 SDF 逐字比对，验证出生点至起点的中心线无阻、起点到目标的直线受阻。沿 geometry_probe_bends_m 折线对每段做连续相交检查，箱体向各轴两侧各膨胀 0.6 m。该折线仅用于几何可达性检查，不能作为调度输入或飞行证据。
- 集成需另行加载模型并覆盖全部障碍和地图范围，尤其注意室外目标 x=24 m。仅沿用 parcel_block 单箱地图会漏障碍。场景不改变现有启动默认值，调度与跟踪仍由 offb_NAV 和 cxr_egoctrl_v1 负责。
