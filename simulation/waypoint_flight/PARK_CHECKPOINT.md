# Industrial park v1.1 — pre-resume checkpoint

The park was added as an optional Gazebo Classic scene. On Gazebo Classic
11.15.1, the packaged static check and verify commands both exited zero.
A subsequent local SITL trial reported arrival signals for six waypoints
before the Codex session stopped; arrival at waypoint seven is unconfirmed.
This checkpoint does not establish navigation or localization accuracy.
The next milestone is a complete system run in the park scene. If it fails,
start with the relevant logs and source, and minimize comparison trials.

Only standalone park assets, the waypoint experiment and its selected
simulation dependencies are included. The redundant source archive,
raw flight outputs, machine-local meshes and build artifacts, and other
working-tree changes are intentionally excluded. Use an existing local mesh
and build setup as described by the simulation README. This is not a
physical-flight test or approval.
