# Delivery simulation interfaces v1

D owns launch and adapters. All ROS names below are absolute inside a private PID and loopback network namespace. The canonical time source is Gazebo /clock (rosgraph_msgs/Clock), /use_sim_time=true. Stamp observations at acquisition in simulation seconds. Use wall monotonic seconds for watchdogs. ENU world, FLU base_link, SI metres, m/s, rad, rad/s, m/s², quaternion xyzw. Frame IDs have no leading slash. Body sensor frames lidar_link and imu_link must have documented fixed extrinsics relative to base_link. No competing transforms or implicit frame relabelling.

| ROS name | Type | Publisher → consumer |
| --- | --- | --- |
| /gazebo/model_states | gazebo_msgs/ModelStates | Gazebo → D truth adapter (model iris, world pose and velocity) |
| /delivery_sim/truth | nav_msgs/Odometry | D → E and baseline EGO/controller adapters, world pose, base_link child, body twist |
| /delivery_sim/obstacle | sensor_msgs/PointCloud2 | D known-box fixture only → baseline EGO, XYZ in world |
| /delivery_sim/sensors/points | sensor_msgs/PointCloud2 | C → experimental perception, XYZ in lidar_link |
| /delivery_sim/sensors/imu | sensor_msgs/Imu | C → experimental estimation, imu_link |
| /delivery_sim/estimated/odom | nav_msgs/Odometry | future estimator → experimental EGO/E, world and base_link after alignment |
| /delivery_sim/estimated/cloud | sensor_msgs/PointCloud2 | future perception → experimental EGO, XYZ in world |
| /delivery_sim/goal | geometry_msgs/PoseStamped | offb_NAV → EGO, world |
| /delivery_sim/ego/planning/bspline | traj_utils/Bspline | EGO → traj_server |
| /delivery_sim/planned | quadrotor_msgs/PositionCommand | traj_server → cxr_egoctrl_v1 and E |
| /delivery_sim/mavros/setpoint_raw/local | mavros_msgs/PositionTarget | original controller chain → MAVROS → simulated PX4 |
| /delivery_sim/mavros/state | mavros_msgs/State | MAVROS → controllers, D, E |
| /delivery/robot_arrived | std_msgs/Bool | future ground robot → offb_NAV, true on arrival, false otherwise |

Baseline uses stock PX4 v1.15.2 Iris, simulation/avoidance/delivery.world, parcel_block, delivery_pad. Truth plus a synthetic known obstacle is a fixture only. Sensor and estimated streams are separate experimental inputs. Never count the fixture as sensor evidence. No FAST-LIO or real inputs in this gate.

A should supply a standalone SDF world path, spawn convention, obstacle collision geometry and delivery coordinates in world. B should declare model name, links, extrinsics and serial-disabled plugin configuration. C should declare native topics/types and a launch path if conversion is needed. D keeps these opt-in pending integration. E can discover each run from the launcher Results line or under XDG_STATE_HOME (default ~/.local/state)/lidardrone/integration.*. Planned outputs are actual.csv and planned.csv with elapsed_s,x,y,z,clearance_m plus graph.json and result.json. Record input provenance, distinguish missing data from zero. No external ROS master. In-namespace observers must be started by D.

Readiness requires advancing clock, fresh finite Gazebo truth for the expected model, matching obstacle and nonempty EGO map, connected simulated MAVROS, original graph and input subscriptions. Experimental readiness additionally requires fresh timestamped sensor/estimate streams and valid transforms. Fail closed on stale or missing data, missing owners or timeout. The controller gate accepts operator inputs only. The operator helper is disabled by default. Only --script-start permits bounded OFFBOARD and normal arm requests to the isolated SITL after readiness. It has no ROS publishers.

## Original-controller gate details

| Interface | Type | Semantics |
| --- | --- | --- |
| /waypoints | ROS parameter, array of PoseStamped-shaped dictionaries | Operator preset loaded by launch. offb_NAV reads it after takeoff. The final invalid-frame entry is ignored by the dispatcher. |
| /delivery_sim/truth_pose | geometry_msgs/PoseStamped | D → offb_NAV, world ENU |
| /delivery_sim/truth_velocity | geometry_msgs/TwistStamped | D → offb_NAV, world ENU linear/angular |
| /delivery_sim/nav_mode | msg/NAV_WYPT_MODE | offb_NAV → cxr_egoctrl_v1. HOLD=0, TRAJ_TRACK=1, LAND=2, TAKEOFF=3, EMPTY=4, CAM_TARGET=5, RETURN=6 |
| /delivery_sim/unused_dispatcher_raw | mavros_msgs/PositionTarget | Unused advertisement isolated from the sole MAVROS command publisher cxr_egoctrl_v1 |
| /move_base_simple/goal | geometry_msgs/PoseStamped | Optional operator RViz goal to offb_NAV, accepted only after takeoff, original handler forces height 1.2 m |
| /aruco_detection/markers | msg/ArucoMarkerArray | Future detector → offb_NAV |
| /aruco_relative_position | geometry_msgs/Vector3 | Future detector → both original nodes |
| /dog_target | geometry_msgs/Vector3 | Original dispatcher output, reserved for future ground integration |

All frame IDs omit leading slashes. The original tracker also broadcasts world → drone_frame. The Gazebo ModelStates input has no timestamp. D uses current simulation time at forwarding. EGO consumes only the truth odometry and known cloud at this stage. The unused marker and ground topics carry no synthetic replies. Only the opt-in start_sitl.py operator helper calls the two simulated startup services. The original nodes require external operator start, then TAKEOFF, PRESET, TRAJ_TRACK. The sole raw setpoint publisher connected to MAVROS is /delivery_sim/cxr_egoctrl_v1. Use graph.json to distinguish registration from delivery and result.json messages to count observed caller IDs.

## Manifest scenes

--scene indoor or --scene outdoor selects simulation/worlds/<scene>.json and its SDF. Runtime snapshots, manifest.json, events.jsonl and map.jsonl accompany the original CSV and graph files. See README.md for timing, input sampling and replay. Use the metrics manifest protocol for these two scenes. The legacy single-box track format continues to use --original. All three remain truth/known-geometry controls.

## Indoor powered Iris shadow mode

Only enabled with `--scene indoor --shadow-lio --script-start`. Additional interfaces in the same private ROS master follow. No shadow streams feed EGO, offb_NAV, cxr_egoctrl_v1 or MAVROS. The operator waits for the first shadow odometry before initiating the test. Losses during flight are scored offline.

| ROS name | Type | Publisher → consumer and coordinates |
| --- | --- | --- |
| /evaluation/truth | nav_msgs/Odometry | Gazebo P3D → recorder, stamped world pose of base_link |
| /delivery_sim/sensors/raw/cloud | sensor_msgs/PointCloud | Gazebo block_laser → /ray_grid, lidar_link |
| /delivery_sim/sensors/ray_grid | sensor_msgs/PointCloud | /ray_grid → /timed_sensors, same frame, range and stamp, SDF ray angles |
| /delivery_sim/sensors/raw/imu | sensor_msgs/Imu | Gazebo → /timed_sensors, imu_link |
| /delivery_sim/sensors/timed | sensor_msgs/PointCloud2 | /timed_sensors → /sensor_lio, lidar_link, two measured exposures |
| /delivery_sim/sensors/imu | sensor_msgs/Imu | /timed_sensors → /sensor_lio, imu_link, acceleration and angular rate only |
| /delivery_sim/lio/odom | nav_msgs/Odometry | /sensor_lio → recorder, camera_init → body at IMU, native velocity unsupported |
| /delivery_sim/lio/cloud | sensor_msgs/PointCloud2 | /sensor_lio → recorder, registered in camera_init |
| /delivery_sim/lio/tf, /delivery_sim/lio/tf_static | tf2_msgs/TFMessage | isolated dynamic LIO transform and static sensor mounts respectively |

The estimator's third input is /clock. Original FAST-LIO may advertise additional outputs inside this private master. The graph check enumerates them and rejects control-chain subscribers. The future /delivery_sim/estimated/* interfaces stay unused. Frame conversion is offline only, described in [README.md](README.md).
