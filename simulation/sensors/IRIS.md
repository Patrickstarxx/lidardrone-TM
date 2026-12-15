# Stock Iris 挂载与原版 FAST-LIO 运动验证

## 运行与边界

仅验证挂载、仿真观测和估计。Gazebo 按时间施加开环外力与力矩，不启动 PX4、MAVROS、QGC、串口、任务或控制器。不会输出 /delivery_sim/estimated/*。本试验没有闭环飞行，也没有模拟 B 的整机、真实 MID-360 或实机噪声。

从仓库根目录逐次运行。沿用 [水平试验依赖和工作区检查](FAST_LIO.md)，另需 ROS Noetic tf、tf2_ros、PX4 v1.15.2 已生成的 Classic models/iris/iris.sdf 与 meshes。PX4_DIR 默认 ~/PX4-Autopilot。下例使用 NUC 现有匹配工作区，可替换为 build_ros1.sh 在 /tmp 新生成的工作区。

```bash
source /opt/ros/noetic/setup.bash
python3 -B -m unittest discover -s simulation/sensors -p 'test_*.py' -v
bash simulation/sensors/run_lio.sh /tmp/lidardrone-catkin.kCZ0kCro --iris
# 水平回归
bash simulation/sensors/run_lio.sh /tmp/lidardrone-catkin.kCZ0kCro
```

每次 Results 目录均在 /tmp。请保留整个目录。measurements.bag 的时间为原始消息头时间，含七个话题。arrival.json 记录到达顺序检查，graph.json 记录启动图，mounts.json 记录实际查询到的 TF 和 mapping 参数。motion.world 是本次场景，sha256 包含源模型、估计器与试验文件校验值，classic-revision 记录插件仓库版本。iris_limits.json 在启动前复制，result.json 初始为失败。仅脚本返回 0 且该次 result.json 中 pass=true 为通过。启动错误查看 server.log、lio.log、sensors.log、core.log，未完成的结果不能当成功。aligned.csv 含原始仿真时刻、基座真值和估计位姿、三维误差、带符号高度及航向误差。若重评，请复制整个目录后执行以下命令，评分会更新副本中的 CSV 和 JSON。

```bash
run=$(mktemp -d /tmp/iris-rescore.XXXXXXXX)
cp -a /tmp/delivery-lio.rp4dB3OP/. "$run/"
python3 -B simulation/sensors/score.py "$run/measurements.bag"
```

## 模型、运动与独立评估

iris_fixture.py 只读解析 stock Iris SDF。base_link 和惯性原点重合，沿用 1.5 kg 机体惯量、机体和四个转子各自的可视及碰撞几何。转子固定在初始位置，合并为一个刚体，无额外转子、传感器质量与关节动力学。关掉机体重力下落，保留仿真 IMU 比力。仅加载 block_laser、imu_sensor、p3d 三个 Gazebo ROS 插件。原文件及全局 PX4 路径无写入。

暂停启动，在新的回环、PID、挂载命名空间中等待传感器和输出连接，读取 TF 并排定力脉冲，再解暂停。前 3 s 静止。3–5 s 平移、爬升并俯仰后回正，5–8.5 s 水平转向，9–11 s 检查静止漂移。用 50 ms 间隔的正弦中点采样施加有界分段常值力和力矩，设定持续时间 49 ms 避免端点重叠。实际轨迹由物理引擎生成，未按真值修正。启动可能有一次 No point, skip this scan!，图、时序、采样覆盖仍须合格。

p3d 从基座独立记录世界位姿，真值只在离线评分中用于插值比较。按估计时刻插值真值位置和展开的欧拉角，航向差归一到 ±180°。使用固定场景初始变换及估计姿态补偿杆臂，未对轨迹拟合平移、旋转、比例或延时。IMU 在静止段检查比力，另以机体 z 角速度积分对照总航向变化。该积分只适用于本例俯仰和转向分开的动作。

[阈值](iris_limits.json) 是本次诊断选定的工程检查。至少升降 0.45 m、水平净位移 0.65 m、航向跨度 25°、俯仰跨度 1.5°。3–8.5 s 的位置、高度、航向 RMSE 上限分别为 0.10 m、0.06 m、3°，全程峰值上限为 0.20 m、0.12 m、6°。终点误差 ≤0.10 m，9 s 后漂移 ≤0.05 m 和 1°。同时检查真值静止、IMU 一致性及 [水平试验数据覆盖规则](FAST_LIO.md)。补充检查要求每帧注册云至少 60% 的点与六个房间平面之一相距小于 0.15 m，其余可能包含柱体和边缘。该检查不等同于地图精度评测。

## 给 D 的接口约定

| 话题 | 类型 | 坐标系 | 标称频率 |
| --- | --- | --- | --- |
| /delivery_sim/sensors/raw/cloud | sensor_msgs/PointCloud | lidar_link | 20 Hz |
| /delivery_sim/sensors/raw/imu | sensor_msgs/Imu | imu_link | 200 Hz |
| /delivery_sim/sensors/timed | sensor_msgs/PointCloud2 | lidar_link | 10 Hz |
| /delivery_sim/sensors/imu | sensor_msgs/Imu | imu_link | 200 Hz |
| /delivery_sim/lio/odom | nav_msgs/Odometry | camera_init → body | 10 Hz |
| /delivery_sim/lio/cloud | sensor_msgs/PointCloud2 | camera_init | 10 Hz |
| /evaluation/truth | nav_msgs/Odometry | world，测量 base_link | 100 Hz |

- Gazebo 独占 /clock，/use_sim_time=true。沿用 [两次曝光模型](FAST_LIO.md)，180×33、0.1–20 m。本文原测试垂直视场为 ±25°，当前共享运动模板为 −7° 至 +52°，下文历史结果仍对应旧模板。type 2 取前后两个半圈，每半圈同一实际采样时刻，间隔 45–55 ms，第一帧为 header，第二帧为估计和注册云时间。time 单位秒。无逐点旋转、真实反射率及物理线号。插件报告时刻未独立标定内部延迟。
- timed.py 同时过滤 IMU，清除仿真姿态。只允许 FAST-LIO 使用 timed、imu、/clock。不要同时启动 adapter.py。iris.launch 引入 fastlio.launch 并设置全局参数，当前仅供本独立图使用。
- FLU 基座到 IMU 平移 (0,0,0.02) m，沿用 stock IMU 位置。到雷达平移 (0.05,0,0.30) m，为本台架选定的避遮挡位置。两处旋转均为单位阵。静态 TF 由 iris.launch 唯一发布。FAST-LIO 固定外参从雷达到 IMU，T=(0.05,0,0.28) m，R=I。评分交叉检查生成 SDF、运行 TF 和估计参数。
- body 是 IMU 原点。给定本场景初始基座 (0,0,1) m，零偏航水平静止，world ← camera_init 固定平移 (0,0,1.02) m、旋转 I。注册云只加该平移。估计基座位置为该平移加里程计位置，再减去估计姿态矩阵乘以 (0,0,0.02) m。基座姿态等于估计姿态。换场景时必须重新确定独立初始位姿和外参。此处只离线换算，没有发布连接两棵 TF 树的动态变换。
- 航向相对初始方向，无绝对航向校正。未验证 twist、协方差、杆臂速度修正、低延迟控制或动态避障。禁止把未验证的零速度当作观测。后续需单独验证速度坐标系、转动杆臂项、时延和掉帧保护，并由 D 统一处理 TF 所有权和估计接口。当前不接原控制器。

## NUC 复测记录

仓库 HEAD 60ef9be40d1b8f88827c94287e978c33f5655d57，未提交的传感器文件版本见各次 sha256。PX4 Classic 子仓库 da7206e057703cc645770f02437013358b71e1c0。原版 fastlio_mapping 的 SHA-256 为 b4bc21aadfbddbc4d1da4a68b1a6a97fe3696d7547f433162aef7ff65b169a05。

| /tmp/delivery-lio. 后缀 | 运动 RMSE m | 高度 RMSE m | 航向 RMSE ° | 峰值 m | 终点 m | 静止漂移 m | 最低平面占比 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| rp4dB3OP | 0.02497 | 0.01040 | 0.4393 | 0.05467 | 0.01763 | 0.0000182 | 84.48% |
| 8fkQHtsJ | 0.02498 | 0.01040 | 0.4394 | 0.05469 | 0.01771 | 0.0000272 | 84.38% |

两次完整入口均通过。实际升高 0.5523 m、水平净位移 0.8331 m、航向跨度 34.398°、俯仰跨度 1.886°。每次 0.4–10.9 s 共 106 对输出，最少 5940 点，最大输出间隔 0.1 s。静止段短且无噪声，不能推断长期漂移。水平回归 IYcEUZ8v 通过，运动 RMSE 0.03544 m。开发中 xoolrjEy 首次录包时离线评分模块尚未完成，初始错误保留在 initial_result.json，后续独立重评未计入上表。临时目录可能被系统清理。
