# 室内宽通道定位对照记录

**结论**　在这一对无 GNSS 仿真中，取消飞控 IMU 的随机启动偏置后，目标下发后第 10–15 秒的 PX4 高度 RMSE 从 17.28 cm 降到 3.34 cm。原始视觉高度没有同步改善，变化主要出现在视觉位置转换到 EKF 参考系的环节。每种条件只跑一次，实际轨迹不同。零偏置仅用于机理对照，不能外推实机标定或任务成功率。

## 条件与数据链

基线为 `e9d5eea` 加本次未提交的仿真适配文件，单独检出该提交不足以复现。Ubuntu 20.04、ROS 1 Noetic、PX4 v1.15.2 SITL、Gazebo Classic 11.15.1、MAVROS 1.20.1，离线使用 Python 3、NumPy、rosbag 和 pyulog 1.4.0。原 Iris、[宽通道](wide.json)、种子 42，目标 ENU (9, 0, 1.5) m。私有 PID、网络和挂载命名空间，仅回环，禁用串口。Gazebo 真值仅供评估和安全检查。

模拟雷达和独立 IMU → 原 FAST-LIO → EGO 的里程计与注册云。原 lidar_to_mavros 复制位姿并按发布时刻重新打戳，经 MAVROS vision_pose 进入 PX4。原 offb_NAV 调度，cxr_egoctrl_v1 依据 PX4 本地里程计跟踪。FAST-LIO 原生零速度字段保持原样。用相同序列化位姿回查源帧，两次无 GNSS 动态记录的桥接年龄中位数均为 188 ms。该值包括估计和重复发布，不能直接当作 EKF 延迟参数。

无 GNSS 使用 EKF2_GPS_CTRL=0，保留机载气压辅助。各组 EKF2_EV_CTRL=3、HGT_REF=3、EV_DELAY=0 ms、BARO_CTRL=1、DELAY_MAX=200 ms（均为 EKF2 前缀）。原始 GPS 消息仍存在。ULog 主实例 0 的 GNSS 融合标志关闭，无 GNSS 位置、高度、速度融合记录。核对 vehicle_visual_odometry 的 NED 位置 (北, 东, 下) 与桥接 (东, 北, 上) 轴交换及高度反号，再查 estimator_aid_src_ev_pos 和 ev_hgt 的 fused、innovation_rejected 和 time_last_fuse。两次无 GNSS 动态组解锁后，视觉水平与高度各自分别融合 978/978、980/980，均无拒绝。

## 两次单变量比较

时间为仿真秒。按原目标时间分别截取 [5,10) 和 [10,15) 秒。下表每格依次列两窗，三维位置取每窗 48 个 LIO 采集时刻，线性插值真值及 PX4，使用已知静止原点和 IMU 杆臂。误差正方向为估计减真值。

| 本机记录后缀 | GNSS 融合 | 飞控启动偏置 σ（m/s²） | PX4 三维 RMSE（m） | 真值最小净空（m） | 最近目标距离（m） |
|---|---|---:|---:|---:|---:|
| buo3gkis | 开 | 0.196 | 0.335 / 0.377 | 1.183 | 0.694 |
| 9flVZIBw | 关 | 0.196 | 0.138 / 0.195 | 1.350 | 0.474 |
| CWKICdIM | 关 | 0 | 0.078 / 0.093 | 1.329 | 0.419 |

首两行仅改变 GNSS 融合。后两行的 ULog 初始参数一致，装配世界逐字节仅改变飞控插件 accelerometerTurnOnBiasSigma，保留 FAST-LIO 的 IMU、飞控随机游走和白噪声。无 GNSS 时 AUTO.LOITER 缺少全局位置，独立未解锁模式检查 26t7orWw 确认 OFFBOARD 下原生预检通过。移动组在原生预检通过后才正常解锁。

**静止对照**　在 [4,14) 秒，XMNySNph → g9FNbeAY 的水平平均加速度向量模从 0.27194 降至 0.01841 m/s²，重建参考系倾角从 1.655° 降至 0.047°。两组视觉水平、高度各 300/300 次融合，全程未解锁。

**动态高度分解**　按每窗 150 个视觉高度观测样本对齐。以向上为正，取原始高度 −vehicle_visual_odometry.position[2]，内部观测 −estimator_aid_src_ev_hgt.observation，输出 −vehicle_local_position.z，真值为机体世界高度减 0.054 m。用 timestamp_sample 匹配，考虑当前 8 ms 滤波周期的半周期校正。

| 启动 σ | 原始视觉平均误差（cm） | 内部观测减原始视觉（cm） | 内部观测平均误差（cm） | PX4 高度 RMSE（cm） |
|---|---:|---:|---:|---:|
| 0.196 | +0.72 / +1.21 | −7.18 / −12.90 | −6.46 / −11.69 | 11.85 / 17.28 |
| 0 | +1.43 / +1.65 | +0.18 / −0.13 | +1.62 / +1.52 | 3.07 / 3.34 |

PX4 的 EKF/ev_control.cpp 和 ev_height_control.cpp 在本配置下用滤波姿态差旋转视觉位置。以飞控姿态乘视觉姿态的逆，用权重 0.001 做四元数球面插值，可估算水平位移投影到高度轴的量。内部滤波四元数未直接记录。第二窗真值平均高度也由 1.834 降至 1.681 m，仍需独立重复。

三次动态组均在 32 秒上限冻结，未达到 0.35 m 内持续 1 秒的任务要求。保留 0.35 m 机体半径及 0.20 m 净空保护。仅诊断模式在确认解锁后将双估计器间距超限改为记录。零启动偏置组冻结耗时 0.897 ms，时钟尾段为零。末端对齐间隔 164 ms 超过 160 ms 门限，全程覆盖检查未通过，两指定窗完整。

## 本机复核和复现

本文仅列方法和汇总。本机 integration.* 中的录包、ULog、路径、轨迹及参数快照未随文发布。以下从仓库根执行，离线只读，需保留各目录及既有 diagnosis.json。若要重新生成 diagnosis.json、errors.csv 和 bridge_stamps.csv，可在独立数据副本上执行 `python3 -B simulation/adapters/diagnose.py "$RUN_COPY"`，该脚本写入指定目录。

```bash
source /opt/ros/noetic/setup.bash
base="${XDG_STATE_HOME:-$HOME/.local/state}/lidardrone"
python3 -B simulation/adapters/static_bias.py "$base"/integration.{XMNySNph,g9FNbeAY}
python3 -B simulation/adapters/compare_bias_height.py "$base"/integration.{9flVZIBw,CWKICdIM}
python3 -B - "$base" <<'PY'
import json, pathlib, sys
for key in ('buo3gkis', '9flVZIBw', 'CWKICdIM'):
    run = pathlib.Path(sys.argv[1]) / ('integration.' + key)
    d = json.loads((run / 'diagnosis.json').read_text())
    for name in ('late1', 'late2'):
        w = d['segments'][name]
        print(key, name, w['complete'], w['n'], w['px4_truth']['rmse'])
PY
```

以下为历史调用方式，**会启动仿真**。按 [运行说明](README.md) 准备依赖和匹配工作区，每次只选一条。静止组保留 AUTO.LOITER 预检失败，诊断组按设计非零退出。零启动偏置动态入口还会读取默认本机状态目录中的 9flVZIBw 原始基线进行逐项核验，缺少该记录时不能直接复跑。

```bash
run=(bash simulation/launch/run_original.sh --scene indoor --wide)
STATIC_IRIS_ACCEL_SIGMA=0.196 "${run[@]}" --no-gnss --fusion-check
STATIC_IRIS_ACCEL_SIGMA=0 "${run[@]}" --no-gnss --fusion-check
"${run[@]}" --fusion-diagnostic --script-start
"${run[@]}" --no-gnss --fusion-diagnostic --script-start
"${run[@]}" --no-gnss --zero-fcu-bias --fusion-diagnostic --script-start
```

## 后续论文实验建议

先固定无 GNSS、原始启动偏置的基线和完整任务判据。建议至少 3 个种子，每种条件每个种子独立重启至少 3 次，组内配对并交错顺序。核验各插件实际随机序列，重复相同噪声时不得视为独立样本。预先规定到达、稳定停留、最小净空、耗时、定位误差、漂移斜率、融合连续性及冻结尾段。保留超时和失败，按独立运行报告成功率与置信区间。零偏置仅作消融，另评估原室内障碍场景。
