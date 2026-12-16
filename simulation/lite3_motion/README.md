# Lite3 机体系速度接口

本目录是可选的 Gazebo Classic 11 / ROS 1 Noetic 仿真模块。调用者给出平面速度。插件在独立 r3 场景中给 12 个关节施加有限力矩。模块不生成配送目标、不发布 `/delivery/robot_arrived`，也不启动 EGO、飞控或实机驱动。

## 在 NUC 运行

从仓库根目录，以普通用户运行。依赖本机 Noetic、gazebo_ros、gazebo_msgs、rosbag、NumPy、Gazebo 11 开发包、C++17、pkg-config，以及支持非特权用户命名空间的 Linux。需要同级 [quadruped_lite3](../quadruped_lite3/) 的 r3 文件。

```bash
# 纯 Python 接口和调度测试，无需启动 ROS
bash simulation/lite3_motion/run.sh --test

# 预检、编译、独立 Gazebo 实跑及离线核对
bash simulation/lite3_motion/run.sh --suite

# 同一配送点的独立运动回归，示例跟踪器直接使用 Gazebo 真值
bash simulation/lite3_motion/run.sh --client simulation/lite3_motion/examples/reach_goal.py

# 可选断连测试，专用发布进程会在运动中退出
bash simulation/lite3_motion/run.sh --client simulation/lite3_motion/tests/disconnect.py
```

[启动器](run.sh) 与项目其他隔离试次共用互斥锁，锁忙退出 3。每次在新目录构建并运行，在单独的网络、PID、挂载和用户命名空间中只开放回环与最小设备集。只在试次目录内把插件装入 `stand.world` 的副本，沿用原出生位姿、直接 ODE `world` 求解器及 1 ms 步长。原 SDF、园区与 F05 场景保持原样。

默认在 `~/.local/state/lidardrone/lite3-motion` 创建独立的 `suite.*` 或 `client.*`，设置 `XDG_STATE_HOME` 时遵循该路径。可用环境变量 `RESULTS_DIR` 指定工作区外的目录，避开 `/tmp`，因为实例会挂载私有临时目录。查看启动器输出的 `Results` 路径。只有 `--test` 不启动仿真。

## 在自己的仿真客户端调用

把以下代码保存为本地 Python 文件，例如 `/home/xxx/my_lite3.py`。使用 `bash simulation/lite3_motion/run.sh --client /home/xxx/my_lite3.py` 运行。启动器复制这一个脚本和本模块到试次目录，客户端进程负责初始化 ROS。只运行自己信任的脚本。

```python
import time
import rospy
from lite3_motion import Lite3Motion

rospy.init_node("my_lite3")
with Lite3Motion() as robot:
    print(robot.capabilities())
    deadline = time.monotonic() + 20
    while time.monotonic() < deadline:
        s = robot.status()
        if s["ready"] and s["state"] == "stopped":
            break
        time.sleep(0.01)
    else:
        raise TimeoutError("initial stance")

    cmd = robot.strafe_left(0.12, duration=3.0)
    if cmd.state == "rejected":
        raise RuntimeError(cmd.reason)
    # 命令立即返回。先确认驱动采纳过本次运动，再等物理停稳。
    seen = False
    deadline = time.monotonic() + 12
    while time.monotonic() < deadline:
        s = robot.status()
        if s["fresh"] and s["command_stamp"] >= cmd.stamp - 1e-6:
            seen |= s["state"] in ("applied", "limited")
            if seen and s["state"] == "stopped":
                print(s["support"], s["held_s"])
                break
        time.sleep(0.01)
    else:
        robot.stop()
        raise TimeoutError("no observed stop")
```

`with` 应覆盖整个动作。退出上下文或调用 `close()` 将取消尚未结束的动作并尝试发送零指令。每个机器人只使用一个命令发布者。自定义客户端退出后，启动器继续运行物理仿真，等到[站稳确认](settle.py)后再收尾。若 10 秒墙钟时间内仍无法确认，试次失败。

### 指令的输入和返回

`base_link` 表示 r3 躯干坐标，+x 向前、+y 向左、+z 向上，绕 +z 的正角速度向左。这里约定机体系名称，不要求运行 TF 发布器。六个方法都接收非负速度幅值 `speed` 和可选的 `duration`，复用同一条速度处理路径。

|非阻塞调用|对应的 `(vx, vy, wz)`|速度单位|
|---|---|---|
|`robot.forward(0.16, duration=3.0)`|`(+0.16, 0, 0)`|m/s|
|`robot.backward(0.16, duration=3.0)`|`(−0.16, 0, 0)`|m/s|
|`robot.strafe_left(0.12, duration=3.0)`|`(0, +0.12, 0)`|m/s|
|`robot.strafe_right(0.12, duration=3.0)`|`(0, −0.12, 0)`|m/s|
|`robot.turn_left(0.50, duration=3.0)`|`(0, 0, +0.50)`|rad/s|
|`robot.turn_right(0.50, duration=3.0)`|`(0, 0, −0.50)`|rad/s|

- `robot.set_velocity(vx, vy, wz, duration=None)` 接受有符号的三个分量，可以多轴组合。例如 `robot.set_velocity(0.08, 0.05, 0.135, duration=3.5)`。每次调用原子替换旧指令与旧截止时间，不排队。`robot.stop()` 或零向量会平顺收步。动作幅值为零同样收步。
- 速度预算 `b = |vx|/0.20 + |vy|/0.14 + |wz|/0.70`。若 `b > 1`，三个分量同时除以 `b`。这是步态参考速度，地面接触和滑移会造成躯干实际速度差异。
- `duration=None` 每次仅发送一个样本。连续跟踪建议以 50 Hz 刷新，最后一个有效时间戳后 0.20 仿真秒仍无新命令，驱动自动收步。有限时长的取值范围是 0.02 至 60 仿真秒。后台线程约每 5 ms 墙钟时间检查一次，按不小于 20 ms 的仿真时间间隔续发，到期发零。时长表示从调用到请求收步的时间，包含加速，结束后还要完成减速和停稳。
- 负的动作幅值、非实数、布尔值、NaN、无穷或无效时长都会返回 `rejected`，取消旧动作并请求零速度。连接或时钟不可用时拒绝运动。拒绝原因见 `Decision.reason`。若发送链断开，驱动本地超时仍然生效。
- `robot.capabilities()` 给出方向列表、坐标系、限幅、周期和停稳条件。指令返回 `Decision(state, target, stamp, reason)`，其中 `applied`、`limited`、`rejected`、`stopping` 是本地处理结果。执行情况以 `robot.status()` 中的新鲜驱动状态为准。

### 时钟、状态与停稳

[客户端](motion.py) 与 [ROS 传输](ros_link.py) 使用仿真时间戳。命令话题 `/lite3_sim/body_velocity` 是非锁存 `geometry_msgs/TwistStamped`，保留原始请求供审计。驱动独立检查时间戳、坐标系、有限性、限幅及未使用分量。非零的 `linear.z`、`angular.x` 或 `angular.y`、乱序或过时的报文会触发拒绝并收步。

[关节插件](MotionPlugin.cc) 每 1 ms 执行一次。它沿当前向量到新目标的连线限制每步变化量，按上述归一化预算从静止到满幅需 0.55 s。正满幅切换到反向满幅约需 1.10 s。零速后继续执行关节站立控制，保留弹簧补偿与关节限矩。只用关节力矩驱动自由底座。

|`status()` 字段|含义|
|---|---|
|`ready`、`fresh`、`closed`|连接是否可用、最近驱动样本是否在 0.20 墙钟秒内、客户端是否关闭|
|`last_command`|本地最近一次决定。读取驱动状态时要核对 `fresh` 和时间戳|
|`stamp`、`command_stamp`、`epoch`|仿真采样时间、最近有效命令时间、暂停或复位计数|
|`state`、`reason`|驱动状态及原因，例如 `limited`、`timeout`、`pause`、`reset` 或 `rejected`|
|`target`、`applied`|限幅后的目标、加减速后的步态参考，均为 `[vx,vy,wz]`|
|`support`、`other_contact`、`held_s`|从低位到高位依次为左前、右前、左后、右后足接触，其他接触标志和连续停稳秒数|

无样本时 `state` 为 `unavailable`。`/lite3_sim/motion_status` 以 100 Hz 发布 JSON 格式的 `std_msgs/String`，`/lite3_sim/joint_states` 以 100 Hz 发布 `sensor_msgs/JointState`，其中 `effort` 为限幅后施加的指令力矩。

- `applied` 和 `limited` 表示驱动接受了目标。进入 `stopping` 后，必须同时满足目标和参考速度归零、四足接地、无其他接触、三维线速度 ≤ 0.02 m/s、角速度 ≤ 0.10 rad/s，连续 1 s 才报告 `stopped`。任一条件失效则重新计时。运动解算不使用 Gazebo 世界位姿。仿真插件使用真值速度确认站稳，记录真值位姿用于复核。站稳本身不代表到达目标。
- 暂停时物理和仿真时长都冻结。短暂停顿可在恢复后继续。若连续 0.20 墙钟秒无物理更新，恢复时丢弃积压指令并收步。驱动收到仿真复位、时间倒退或单步前跳超过 0.05 s 时也取消旧目标并增加 `epoch`。客户端遇到时间倒退、前跳超过 0.20 s、驱动计数改变或连接失效会终止定时续发。恢复时驱动会同时消费积压回调和订阅消息，在关节更新前取消旧目标。恢复后需重新下达有效指令。并未用重设模型位姿的方式验证复位。
- 如果调用进程异常退出，插件在同一 Gazebo 进程内独立执行超时和收步。若整个仿真已终止，则无法继续物理收步。

## 供后续独立轨迹跟踪器使用

[步态层](Gait.hh) 沿用 `35c365a` 的 `simulation/lite3_park_walk/ParkWalk.cc` 与单目标试次的对角相位、足端曲线、逆运动学和力矩控制。每只足的平面参考速度为 `(vx − wz·ry, vy + wz·rx)`，其中 `(rx,ry)` 是足相对躯干的名义坐标。横移直接改变横向足端轨迹，旋转按各足位置分配速度，目标是绕躯干中心旋转。r3 的 HipX 轴指向 −x，先解侧摆角再做平面逆解。URDF 转 r3 时 HipX 不变、HipY 加 0.65 rad、Knee 减 1.30 rad。

未来跟踪器应独立接收带时间戳和 `map` 或 `odom` 坐标系的平面参考轨迹、同一时刻的里程计和必要的 TF。先在共同坐标系计算跟踪参考 `ux, uy, wz`，再按当前偏航角 `yaw` 转换。每个控制周期只刷新一次，轨迹过期、里程计中断或坐标变换不可用时调用 `stop()`。

```python
from math import sin, cos

# 已由外部跟踪器完成时间对齐、坐标变换、位置误差和航向误差处理
vx =  cos(yaw) * ux + sin(yaw) * uy
vy = -sin(yaw) * ux + cos(yaw) * uy
decision = robot.set_velocity(vx, vy, wz)
```

跟踪器必须检查地面可行性并拒绝未转换的空中轨迹，不能将航迹高度或垂直速度直接传给四足机器人。`world` 与 `map/odom` 之间的关系需要单独确定。[单点示例](examples/reach_goal.py) 用 Gazebo 真值代替里程计做平面坐标转换，目标 z 只用于核对。当前模块没有 EGO 连接、地图避障或配送状态机。

## 证据和功能判据

`--suite` 在同一世界依次执行六个方向、三轴组合、连续刷新后断流、未停稳换向与显式停止、无效输入、暂停恢复和恢复后的首条新指令，共 12 项。[测试程序](exercise.py)每段等待停稳。[离线核对](review.py)把世界轨迹旋转到各动作起点机体系，展开偏航角，核对独立录包、实际关节运动、对角支撑与每个停稳窗口。

- 平移要求主方向有符号位移至少 0.15 m，非主轴峰值不超过 0.10 m 且不超过主位移的 40%，偏航变化峰值不超过 0.30 rad。
- 原地转向要求指定符号偏航至少 0.45 rad，中心距起点的全程最大半径不超过 0.10 m。
- 三轴组合要求前向、左向净位移各超过 0.06 m，正偏航超过 0.10 rad。换向要求先向前超过 0.12 m，替换后退回超过 0.12 m。暂停恢复时，先验证旧动作没有继续。重新发出的第一条后退指令须单独获得带相同时间戳的驱动确认，随后才允许续发。所有动作都要验证实际停稳。判据仅用于功能检查。

保留 `motion.bag`、`physics.csv`、`truth.csv`、`commands.csv`、`review.json`、`events.jsonl`（套件）、`exit.log`、`reproduce.txt` 及源码快照。自定义 `--client` 保留原始 bag、物理日志、客户端输出及退出后站稳记录。只有套件和两个内置示例自动导出真值、指令 CSV 和专项判定。`MOTION_PASS`、`POINT_MOTION_PASS` 和 `DISCONNECT_PASS` 分别代表上述三类检查，均不代表导航精度或配送交接通过。

可在结果目录的副本中离线复算，脚本会重写派生 CSV 和 `review.json`，无需启动 ROS master。

```bash
source /opt/ros/noetic/setup.bash
cd /path/to/copy-of-results
python3 -B -m lite3_motion.review . suite   # 单点和断连试次分别改为 point 和 disconnect
```
