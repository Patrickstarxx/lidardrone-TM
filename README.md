# lidardrone-TM

本项目用于验证民用机器人快递协同方法。空中机器人通过机载传感器定位和识别配送点，地面配送机器人接收配送点信息并反馈是否到达。

## 配送机器人到达反馈

地面端在 ROS 1 话题 `/delivery/robot_arrived` 发布 `std_msgs/Bool`：`true` 表示已到达配送点，`false` 表示尚未到达。机载 `offb_NAV` 订阅该话题。部署时请同步更新地面端的发布话题；机载端不再订阅旧话题。

## 编译

在仓库根目录执行以下命令。只构建 ROS 1 工作区，不启动任何节点。

```bash
bash build_ros1.sh
```

每次运行都将当前 `src/`（含本地改动）复制到新的 `/tmp/lidardrone-catkin.XXXXXXXX`。排除 build、devel、install、Git 和 Python 缓存，在副本中将 Livox 的 `package_ROS1.xml` 复制为 `package.xml`。无需运行供应商的 `build.sh`，它可能清理原有工作区。默认并行度为 2，内存有限时可设 `JOBS=1`。成功后终端打印 `Built .../devel/setup.bash`。工作区保留供检查，路径可能随系统清理临时文件而失效。更改源码后需重新执行。

### 构建依赖

以下为 Ubuntu 20.04 amd64 上的复现基线。脚本不会安装系统包。

- Bash、GNU tar、coreutils、curl、CA 证书、build-essential（G++ 9.4.0）、CMake 3.16.3、pkg-config、python3-dev（3.8）。
- ROS 1 Noetic（`/opt/ros/noetic`），ros-noetic-desktop-full 1.5.0、catkin 0.8.12、ros-noetic-cmake-modules 0.5.2、ros-noetic-eigen-conversions 1.13.4、ros-noetic-roslint 0.12.0。需要 pcl_ros、cv_bridge、rviz、tf、rosbag 和消息生成工具。
- libapr1-dev 1.6.5、libarmadillo-dev 9.800.4、libeigen3-dev 3.3.7、libopencv-dev 和 libopencv-contrib-dev 4.2、libpcl-dev 1.10、libboost-dev 1.71、qtbase5-dev 5.12.8。
- ros-noetic-mavros-msgs 1.20.1 及其依赖（包括 geographic_msgs 0.5.6、uuid_msgs 1.0.6）。支持系统安装或用户目录解包，默认解包根为 `~/.local/share/lidardrone/noetic-mavros/root`，可用 `MAVROS_OVERLAY_ROOT` 指定包含 `opt/ros/noetic` 的目录。
- 仓库内 livox_ros_driver2 1.0.0 使用 [Livox-SDK2 v1.3.1](https://github.com/Livox-SDK/Livox-SDK2/tree/f5d9375f84efe2b15bc0a052d3e18482ed13adf4)。默认下载固定提交的 [源码归档](https://codeload.github.com/Livox-SDK/Livox-SDK2/tar.gz/f5d9375f84efe2b15bc0a052d3e18482ed13adf4)，按脚本内 SHA-256 校验后仅编译静态库。离线时可用 `SDK2_ARCHIVE=/path/to/sdk.tar.gz bash build_ros1.sh` 指定同一归档。已有匹配的头文件和静态库时可直接运行 `bash build_ros1.sh /path/to/include /path/to/liblivox_lidar_sdk_static.a`，此模式由调用者确认版本。

## 仿真

独立工具链和通信检查见 [simulation/README.md](simulation/README.md)。

在已按上述仿真说明构建 PX4 v1.15.2 和 Gazebo Classic 11.15.1 的主机上，从仓库根目录运行 `bash simulation/check_sitl.sh`。另需 Git、util-linux（允许非特权用户创建用户、网络和 PID 命名空间）、iproute2、MAVROS 和 mavros_extras 1.20.1、libmavconn 1.20.1、MAVLink 2025.5.5、GeographicLib 1.50.1 和 EGM96-5 数据。该检查可独立于上面的 catkin 构建运行。通过条件是输出 `PASS`、`connected=True`、`armed=False` 和有限的本地位姿，进程退出码为 0。检查仅覆盖隔离仿真通信，不覆盖任务控制和避障。

### 工业园区 v1.1（可选）

工业园区是独立的 Gazebo Classic 11 场景，不替换现有默认场景。已纳入仓库，无需重新下载或解包。从仓库根目录执行：

```bash
cd simulation/industrial_park
sha256sum -c SHA256SUMS
./run.sh check
./run.sh verify
./run.sh gui       # 可选，需要本机图形会话
```

上述入口只检查或预览静态场景，不启动 ROS 或 PX4。NUC 本机使用 Gazebo Classic 11.15.1：`check` 和 `verify` 均以 0 退出，11 处净空、16 个静态对象、25 个雷达测点、4 处物理接触通过，GUI 预览已核验。随包[场景说明](simulation/industrial_park/README.md)及[验收基线](simulation/industrial_park/VALIDATION.md)保留原始云端测试记录；它们不是本机飞行验收。

园区七航点实验见[手动复现步骤与命令](simulation/waypoint_flight/README.md#手动复现工业园区七航点f05)和[历史实验检查点](simulation/waypoint_flight/PARK_CHECKPOINT.md)。2026-12-15，NUC 上两次已有的园区试飞均完成七个航点。第三段复盘确认绕行和下降已出现在 EGO 重规划轨迹中，跟踪器随后执行；本轮复盘未重飞、未改代码。结果仅说明原控制链在 Gazebo/PX4 SITL 中跑通，不包含定位精度、Lite3 联动或实机验收。
