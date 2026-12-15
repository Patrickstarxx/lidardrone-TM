# 可选配送机体：delivery_quad

此目录仅导入本地 Gazebo Classic 模型，**不替换 Iris，也未接入 controller 任务入口**。原始 `model.sdf`、`model.config` 与 23 个网格按交付包保留。目标环境为 Gazebo Classic 11.15.1、PX4 SITL v1.15.2、ROS Noetic；未针对其他版本验证兼容性。

## 本地使用

在仓库根目录运行下列命令，只校验模型，不启动 Gazebo 或 PX4。若在专用隔离仿真场景中使用，可通过 `model://delivery_quad` 显式引用；默认场景仍用 Iris。不要将项目根之外的模型目录作为必需路径。

```bash
export GAZEBO_MODEL_PATH="$PWD/simulation/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
(cd simulation/models && sha256sum -c delivery_quad.meshes.sha256)
GAZEBO_MODEL_DATABASE_URI= gz sdf -k simulation/models/delivery_quad/model.sdf
```

## 来源和使用边界

模型来自交付包 `delivery_quad_Classic11_PX4_1.15.2.zip`（SHA-256：`79ec76b1c46518a20764dd47c001f25f91e4d488f06b609d895b127a1014f8d8`）。STL 是由装配体 CAD 和简化部件派生的米制视觉网格，使用原文件名，**不应再次缩放**。网格可再分发权利尚未核实；本机保存于 `delivery_quad/meshes/`，默认排除 Git 跟踪，不应强制加入或打包发布。其他合法持有交付包的复现者可从该包把 23 个网格放入相同本地路径并校验哈希。未导入交付包的脚本、日志或验收用机型配置。

隔离验收中，原机体在 250 Hz 通过加载、静置、正常预检后的起飞和四路旋向检查；随后 10 秒悬停实测高度为 **2.84–3.36 m**，未通过交付包的 **1.5–2.7 m** 高度判据，未验降落，暂不用于论文正式实验。空载质量 1.50 kg、惯量和推力等均为估算，尚未用实机数据标定。激光雷达、相机仅有挂点，不输出点云或图像；飞控模拟 IMU 不能替代雷达自带 IMU。模型含仿真通信插件和虚拟 GPS，完整动态试验只应在独立回环、禁用实机串口的 SITL 环境中另行验收。

## 可选传感器 SDF（仅装配文件）

复用 [C 的模板与接口](../sensors/README.md)。请在仓库根目录运行；下面只生成和校验临时 SDF，不启动任何服务，不改原 SDF。默认仅装雷达和雷达 IMU，可用 `--camera` 加相机。不要把生成文件重定向到原始 `model.sdf`。

```bash
out=$(mktemp --suffix=.sdf)
python3 -B simulation/models/assemble.py --emit-sdf --camera > "$out"
GAZEBO_MODEL_PATH="$PWD/simulation/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}" \
  GAZEBO_MODEL_DATABASE_URI= gz sdf -k "$out"
rm -- "$out"
```

| 模板部件 | 挂点及暂定位置（相对 base_link，FLU，m） | ROS 输出帧 |
| --- | --- | --- |
| 雷达及独立雷达 IMU | `lidar_mount`，(0, 0, 0.101)，同原点同方向 | `lidar_link`、`imu_link`（C 接口） |
| 飞控 IMU（原有，未经改动） | SDF 的物理 `imu_link`，(0, 0, −0.0235) | 无来自本装配的 ROS TF 或雷达 IMU 话题 |
| 理想下视相机 | `camera_mount`，(0.079, 0, 0.04)，继承 C 的俯转 π/2 | `camera_optical_frame` |

相机光学坐标 XYZ 对应安装系 −Y、−X、−Z；光学帧至安装帧四元数（xyzw）是 (√0.5, −√0.5, 0, 0)，仅对应当前暂定安装。SDF 链接不自动成为同名 ROS TF；未来的唯一 TF 发布者必须将 C 的 ROS `imu_link` 指向雷达 IMU，不得同时把机械同名飞控链接发布成该 TF。传感器质量未另加，挂点、朝向和安装质量未标定；相机在固定机体上的渲染冒烟见下，动态遮挡尚未验证。当前雷达模板是规则快照，未经验证的 MID-360 扫描时序、逐点时间和去畸变不能用它代替。没有自动接入 FAST-LIO，也没有证明数据率、遮挡或闭环表现。

## 悬停验收离线复核

`hover_review.py` 读取原独立模型验收的 `poses.csv` 与 PX4 ULog（需 NumPy、pyulog；参数为这两个文件的路径），输出 JSON，不改动输入。它按 Gazebo 仿真秒数和 PX4 启动时间对齐，在 40.864–50.844 s 的 216 个悬停观测点重算；NED 高度取反并明示世界、局部和 Home 三个基准。原始 GPS 未记录采样时间，按发布时间近似；气压用标准大气近似并减静置中位数，仅用于差分。

以落地静置模型高度 0.0775 m 为零，实测平均离地高度 **3.142 m**、超出 2.0 m 名义起飞高度 **1.142 m**。按同一时刻分解平均值：世界高度相对 PX4 的 Home 高度估计差 **+0.774 m**，PX4 估计高于本地目标 **+0.292 m**，本地目标相对当时 Home 又比 2.0 m 高 **+0.076 m**。Home 在解锁时为本地向上 0.417 m、起飞检测时更新至 0.339 m，而后期目标仍接近 2.416 m。后段原始 GNSS/气压差分相对真值均差约 −0.006/+0.053 m，不能简单归因于原始传感器有一米错误；需分开检查参考系、估计融合及高度跟踪。此验收使用 GNSS 为高度参考（`EKF2_HGT_REF=1`），不是原 Iris 的无 GNSS/视觉高度参考试验；不把结果外推到实机，也不据此调电机或控制器。

## 固定机体传感器冒烟

`bash simulation/models/smoke.sh --camera`（省略 `--camera` 只查点云和雷达 IMU）。需要 Gazebo Classic 11、ROS Noetic 和现有可用 X 显示（仅相机模式）。命令只启用私有 loopback 及 PID/Mount 空间，使用独立的 `/delivery_model_smoke/` 话题；临时 SDF 固定机体并移除飞控通信、动力和 GPS 插件/传感器，不启动 PX4、有线设备或实验控制器。若已发现其他 Gazebo/PX4 进程就退出。输出目录包含 SDF、ROS/Gazebo 日志、`sensor_result.json` 和 `exit.log`，退出时销毁私有进程空间。

一次 NUC 固定机体含相机冒烟通过：`lidar_link` 的 PointCloud/PointCloud2 各 26 帧、10 Hz，最后一帧 4,122 个有效回波，识别到静台墙面和地面；`imu_link` 的原始/适配 IMU 分别 547/548 帧、200 Hz，适配后静止比力 (0,0,9.81) m/s²、角速度为零并屏蔽仿真姿态；`camera_optical_frame` 的 rgb8 图像及 CameraInfo 320×240 同时间戳 27 对、10 Hz。监测到的所有时间戳均为正且严格递增，Gazebo 仿真时间约 2.75 s。该验收不等于动态传感器、FAST-LIO 或整机飞行验收。

## 配送机体几何的被动运动传感器台架

在仓库根目录执行 `bash simulation/models/motion.sh --check /tmp/lidardrone-catkin.XXXXXXXX`，替换为现有干净工作区；用 `--run` 替换 `--check` 才启动一次约 11 仿真秒的无界面实验。独立 loopback、PID、Mount 空间；不涉及飞控、执行器、硬件、相机、controller 或默认入口。若存在其他 gzserver/PX4 则退回。每次输出独立的 `~/.local/state/lidardrone/model-sensor-motion.*`，保存临时世界、评分器、阈值和哈希；实际运行另有 `measurements.bag`、`graph.json`、`mounts.json`、`aligned.csv`、`result.json`、`exit.log`。只校验文件时不产生实验数据，不能算通过。

- 从原模型取 15 个碰撞体和 lidar_mount 位姿，固定在 C 的单位质量、单位惯量滑台，不复用真机或飞行器动力学。雷达及其独立 IMU 均在 base_link 上方 0.101 m（不使用飞控 IMU）。沿用 C 的单独房间、平动/俯仰和偏航时窗，缩放载荷以给滑台约 0.83 m 水平、0.55 m 垂直位移、1.83° 俯仰和 34.5° 偏航激励。3–8.5 s 运动，≥9 s 检查静止。真值仅供离线评分，按预先声明的初始位置及安装杆臂还原机体，不拟合轨迹。
- C 运动模板使用 20 Hz、180×33、垂直 −7° 至 +52°（原台架记录为 ±25°）的 Gazebo ray，每两次曝光按原时间戳组成一帧 10 Hz type-2 点云，IMU 200 Hz。不是静态测试的扫描配置，也不是标定 MID-360。临时派生脚本按确切锚点复用 C；模板不匹配就报错，不修改 C。核验实际发布/订阅、帧、逐点时间、原始数据重建、时间覆盖、配准云房间几何和轨迹。沿用 ../sensors/iris_limits.json 和 score.py 门槛，另要求原始点云、双 IMU 流、合成点云和里程计平均频率在标称 ±3% 内（台架自定义）。仅说明被动台架运动数据链，不能外推动力学、实飞、真实外参或整机闭环。
