# Lite3 独立站立仿真

从仓库根目录运行以下命令。完整检查需要 Gazebo Classic 11、ROS 1 Noetic、gazebo_ros 和 gazebo_msgs。请先确认 NUC 上的 Gazebo 和 PX4 任务均已结束。

    cd simulation/quadruped_lite3
    python3 check.py --static
    source /opt/ros/noetic/setup.bash
    python3 check.py

脚本使用独立端口启动自己的 roscore 和 gzserver，检查四足地面碰撞、自由底座姿态及左前侧摆关节响应。退出 0 表示所选检查通过，77 表示缺少运行环境。需要图形查看时，在空闲机器的本目录运行：

    GAZEBO_MODEL_DATABASE_URI='' GAZEBO_MODEL_PATH="$PWD/models" gazebo stand.world

## 验收条件

站立依赖随包 stand.world 的 ODE world 直接求解器、1 ms 步长和标准重力。被动弹簧仅用于验证。NUC 在 Gazebo Classic 11.15.1 上独立复验了 100 个样本、11.076 仿真秒，四足均触地，机体最大纵向漂移 5.825 mm，左前侧摆关节响应 0.015411 rad。以上数据只适用于此模型与世界的组合。使用其他世界或求解器时须重新测量滑移。步态、导航、传感器和联合飞行均超出本次验收范围。

FL/FR/HL/HR 分别代表左前、右前、左后、右后。每腿 HipX、HipY、Knee 的 SDF 零位对应官方 URDF 的 (0, −0.65, 1.30) rad。单位为米、千克、弧度。模型、世界、验收脚本和构建脚本取自已验收第三版，归档 SHA-256 为 831844318303cf38474c5c970ae0a3f05f4c6987f94f60309123a34b5b864215。

## 来源和许可

原始 URDF 以及 torso、hip、thigh、shank 四个低面数 STL 均来自 DeepRoboticsLab 的 Lite3/urdf，版权归 DeepRoboticsLab（2024），采用 BSD 3-Clause。保留的 URDF 在 source/Lite3.urdf，网格在 models/lite3/meshes。build.py 可由原始 URDF 再生成 SDF，保留关节与惯量，补全足球惯量并设置验证用站姿和弹簧。[固定上游提交](https://github.com/DeepRoboticsLab/deep_robotics_model/tree/b428a57aefbbd8955e6a610dd3bebd92c2e8cbf5/Lite3/urdf) · [许可证原文](source/LICENSE.txt) · [官方机械参数](https://developer.deeprobotics.cn/docs/lite3/guide/hardware/mechanics/)
