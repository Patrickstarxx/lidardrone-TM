# PX4 / Gazebo Classic 独立验证

基线：Ubuntu 20.04、ROS 1 Noetic、PX4 v1.15.2、Gazebo Classic 11、MAVROS 1.20.1。通用工具单独安装，不随工程打包。

```bash
cd ~/PX4-Autopilot
CMAKE_BUILD_PARALLEL_LEVEL=2 DONT_RUN=1 make -j2 px4_sitl gazebo-classic
cd ~/lidardrone-TM
bash simulation/check_sitl.sh
```

该检查只在隔离的回环网络中启动 Gazebo、PX4 和 MAVROS，验证连接和本地位姿。不运行项目规划器、控制器或硬件驱动，不解锁、不发送飞行指令，也不弹出图形窗口。退出时由 PID 命名空间清理进程。

可用 `PX4_DIR` 指定 PX4 路径。脚本接受系统安装的 MAVROS（需另有 GeographicLib EGM96 数据），也接受通过 `MAVROS_OVERLAY_ROOT` 指定的用户级依赖解包根；默认检查 `~/.local/share/lidardrone/noetic-mavros/root`。日志默认保存在 `~/.local/state/lidardrone/`（可用 `XDG_STATE_HOME` 更改）。

## 第 2 步 · 单机定障绕行

详见 [闭环复现、指标与日志](avoidance/README.md)。从仓库根运行 `bash simulation/run_avoidance.sh`。仅在独立命名空间中解锁模拟器。原有 `bash simulation/check_sitl.sh` 仍执行不解锁的通信检查。

可选独立模块见 [Lite3 四足站立仿真与验收](quadruped_lite3/README.md)。
