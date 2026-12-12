# Gazebo Classic 传感器独立验证
另见 [Stock Iris 挂载、旋转与高度验证](IRIS.md)。
另见 [原版 FAST-LIO 独立运动验证](FAST_LIO.md)。下文只描述静止快照台架。

本目录对应 [D 的接口 v1](../launch/interfaces.md)。只运行静止台架、Gazebo ROS 插件和观测适配器。无需 B 的模型、工程编译、PX4、MAVROS 或飞控。不会启动控制器、估计器或发送指令。通过只证明仿真数据链路和局部几何，不能作为 MID-360、动态去畸变、定位精度或任务闭环验证。

## 从仓库根目录运行

```bash
source /opt/ros/noetic/setup.bash
python3 -B simulation/sensors/test_adapter.py -v
bash simulation/sensors/smoke.sh
bash simulation/sensors/smoke.sh --camera
```

环境为 Ubuntu 20.04、Python 3.8、ROS Noetic（rospy、message_filters、geometry_msgs、sensor_msgs、gazebo_ros、gazebo_plugins）、Gazebo Classic 11、iproute2、timeout 和允许非特权用户建立网络与 PID 命名空间的 unshare。使用系统 Python。默认关闭渲染，日志中的显示不可用警告可预期。相机需要可用的本机 X/GL 渲染环境，只运行 gzserver，无 gzclient。每次使用独立回环网络和私有 roscore，目录在启动时打印的 /tmp/delivery-sensors.*，保存 fixture.world 以及 core.log、server.log、adapter.log。60 秒墙钟上限，退出时 PID 命名空间清理进程。

台架原点在世界 (0,0,1) m，朝向与世界一致。check.py 在 25 秒单调时钟内检查 /clock、数据新鲜度、输出时间递增、点云和 IMU 原始时间匹配、帧名、XYZ 字段与长度、静止比力和角速度。前墙 x=3 m、地面 z=-1 m（传感器系），要求有正前方和地面回波，超过 95% 的点距相应平面小于 0.1 m 且在边界容差内。相机另查同时间图像和内参、焦距及左上红色地砖。离线测试覆盖无效值、裁剪、错误坐标系、零时间、重发与乱序、姿态剔除。

## B 和 D 的接入约定

B 可参考 fixture.py 将 sensors.xml 根元素下的 sensor 子元素插入一个 FLU 刚性 link。根元素仅供模板解析。无需相机时省略 camera。检查机身遮挡、自反射、挂载偏移和动力学。当前模板各传感器共原点，lidar_link 和 imu_link 相对 base_link 均为零平移、单位旋转。相机 Gazebo 光轴沿局部 +X，绕 Y 俯转 π/2 朝下。camera_optical_frame 的 XYZ 轴分别对应机体 -Y、-X、-Z，四元数 xyzw 为 (√0.5, -√0.5, 0, 0)。若移动安装 link，须合成实际安装变换并同步修订标定。

D 在同一私有命名空间、/use_sim_time=true、Gazebo 独占 /clock 时执行以下命令（路径从仓库根起）。无需启动独立台架。仅安装雷达和 IMU 时省略 _camera:=true。由 B/D 指定唯一的静态 TF 发布者，适配器和台架均不发 TF。接入前验证各时刻 TF、发布者唯一性及数据新鲜度。仿真时间回退时随仿真一起重启适配器。

```bash
python3 -B simulation/sensors/adapter.py _camera:=true
```

以下均相对 /delivery_sim/sensors/，消息属于 sensor_msgs。相机名称待 D 确认。

| 插件原始话题 | 适配后话题 | frame_id | 标称频率 |
| --- | --- | --- | --- |
| raw/cloud (PointCloud) | points (PointCloud2) | lidar_link | 10 Hz |
| raw/imu (Imu) | imu (Imu) | imu_link | 200 Hz |
| raw/camera/image_raw (Image) | camera/image_raw (Image) | camera_optical_frame | 10 Hz |
| raw/camera/camera_info (CameraInfo) | camera/camera_info (CameraInfo) | camera_optical_frame | 10 Hz |

保留插件采集时刻，拒绝错误帧、零时间及不递增的输出。图像与 CameraInfo 仅按相同时间戳配对，插件可能重复发帧。相机为 320×240、rgb8、水平视场 1.2 rad 的理想针孔。IMU 仅转发有限的角速度 rad/s 和比力 m/s²，去掉仿真姿态并设 orientation_covariance[0]=-1。禁止估计器订阅 raw/imu 的姿态或使用真值。零噪声台架没有标定噪声模型。未接入 /delivery_sim/truth、已知障碍或 estimated 输出。

CPU block_laser 按 360×33 条射线进行规则快照，水平约一周、垂直 ±15°。只保留距离 (0.101,19.99) m 内的有限回波，避免 0.1 和 20 m 截断值。修改量程时同步修改 adapter.py。无回波时不发布空云。输出为米制 float32 XYZ，无强度、线号和逐点时间。边缘及角度离散误差仍在，未验证运动场景。

## 原工程边界

- src/odometry/src/FAST_LIO/config/mid360.yaml 指定 lidar_type=1、scan_line=4。src/laserMapping.cpp 在该模式订阅 livox_ros_driver2/CustomMsg 和 sensor_msgs/Imu。未来可将 IMU 输入参数指向上述 imu。当前 XYZ 云无法用话题重映射接入。配置的 extrinsic_T 为 (-0.011,-0.02329,0.04412) m，不能直接套用到共原点台架。
- src/odometry/src/livox_ros_driver2/msg/CustomMsg.msg、CustomPoint.msg 和 src/lddc.cpp 定义首点 timebase 为 uint64 纳秒，header.stamp 对应该时刻，point_num 对应数组长度，另有 lidar_id、rsvd。每点含 float32 XYZ、uint8 reflectivity/tag/line、相对首点的 uint32 offset_time 纳秒。FAST_LIO/src/preprocess.cpp 按 line < N_SCANS 和 tag 掩码 0x30 为 0 或 0x10 筛选，将 offset_time 除以 10⁶ 得毫秒供扫描结束时间和去畸变使用。不能用统一零值或人为均摊替代逐点采样。
- FAST_LIO/src/preprocess.h 的类型 2 需要 intensity、time、ring，类型 3 使用 t、ring、intensity、reflectivity、ambient、range 等字段。原驱动另有 timestamp 字段的 PointCloud2，三者不能互换。下一步需要能提供实际采样时间和扫描模式的模拟源或独立验证的快照估计器，再由 D 对齐 camera_init/body 与 world/base_link。当前不启动 FAST-LIO。
- src/cam/src/aruco_detect.cpp 可在 D 的私有仿真图中使用 ROS 参数 /usb_cam/image_raw:=/delivery_sim/sensors/camera/image_raw，并将其里程计输入单独映射至已验证的模拟估计源。该程序使用 cv_bridge 转 BGR、弹窗且硬编码内参与畸变，不消费 CameraInfo，直接将光学坐标向量当作机体系，首帧也未等待里程计。因此只说明图像类型兼容，禁止据此判断距离或着陆精度。src/cam/scripts/aruco_img_multi.py 直接打开 VideoCapture(0)，无法通过话题重映射使用，本测试不运行它。
- 集成任务调度和跟踪仍由 offb_NAV 与 cxr_egoctrl_v1 负责。本目录未改动这些入口，尚需 B/D 验证实际安装、TF、渲染、估计和整机链路。
