# movement_controller

ROS 2 Jazzy package that provides a vendor-agnostic action interface for executing
collision-aware, optionally blended multi-path trajectories on industrial robot
arms using MoveIt 2.

Motion is planned by two complementary MoveIt planners behind a single action:

- **PILZ** industrial motion planner for `LIN` and `CIRC` cartesian segments
  (with optional blending between consecutive paths).
- **OMPL** for collision-aware `PTP` (point-to-point) motion.

A `PlanningCoordinator` routes each trajectory group to the correct planner,
threads the end state of one group into the start state of the next, and runs
**look-ahead planning** asynchronously so the next group is planned while the
current one executes.

The robot hardware (driver, robot state, payload) is handled by a separate
robot controller node (package `robot_controller`), which this node configures,
activates and supervises. The robot is described by static URDF and SRDF files;
in simulation the launch file also starts a headless Gazebo server and spawns the
robot from the same URDF.

## Highlights

- Lifecycle-based controller node (`rclpy.lifecycle.LifecycleNode`)
- Single action API for ordered, mixed-motion trajectory execution:
	- Action: `movement_controller/execute_trajectory`
	- Type: `movement_controller/action/ExecuteTrajectory`
- LIN / PTP / CIRC path segments via `TrajectoryPath.msg`
- Dual-planner routing: PILZ (LIN/CIRC) + OMPL (collision-aware PTP)
- Asynchronous look-ahead planning pipelined with execution
- Optional path blending (grouped execution based on blend radius)
- Goal-level constraint validation (workspace box, orientation tolerances,
	speed/acceleration caps) with per-joint C-space limits enforced globally
- Goal cancellation support (including the MoveIt cancellation workaround topic)
- Robot controller supervision: activates the robot controller, deactivates it on a
	robot fault, reports the fault on `/fault` and re-activates it periodically
- Sim/real branching handled entirely at the launch layer (`simulated` arg)

## Package Layout

```text
src/movement_controller/
|- action/ExecuteTrajectory.action        # action definition
|- srv/InSession.srv, CloseSession.srv    # movement session (lock) services
|- msg/TrajectoryPath.msg                 # per-segment path message
|- movement_controller/
|  |- movement_controller.py              # MovementController lifecycle node
|  |- models/                             # Pydantic DTOs (goal, path, constraints, plan, session)
|  |- services/                           # PlanningCoordinator, PILZ/OMPL planners, RobotControllerSupervisor
|  |- enums/                              # MotionType / CircType / FeedbackStatus enums
|  |- exceptions/                         # domain exceptions
|  `- utils/                              # TrajectoryGrouper
|- launch/
|  |- launch.py                           # robot description, MoveIt, this node, world managers (+ Gazebo)
|  `- rviz.launch.py                      # RViz with MoveIt (used by rviz_gui)
|- config/
|  |- joint_limits.yaml                   # velocity/accel + position (C-space) limits
|  |- pilz_cartesian_limits.yaml          # cartesian speed/accel caps
|  |- kinematics.yaml
|  |- moveit_controllers.yaml
|  |- ompl_planning.yaml
|  |- pilz_industrial_motion_planner_planning.yaml
|  `- moveit.rviz
|- scripts/
|  |- movement_controller                 # installed console entry point
|  |- gazebo_gui                          # Gazebo GUI attached to the running server
|  `- rviz_gui                            # RViz with the MoveIt motion planning plugin
`- tests/
	 |- unit/
	 `- integration/
```

## Prerequisites

- Ubuntu 24.04
- ROS 2 Jazzy
- MoveIt 2 for Jazzy (with PILZ and OMPL planning pipelines)
- Gazebo Harmonic + `ros_gz_sim` / `ros_gz_bridge` / `gz_ros2_control` (simulation)
- `robot_controller` package (robot driver supervision, e.g. `ur_robot_driver` for UR)
- `world_manager` package (MoveIt and Gazebo world managers)
- Python 3.11+

If you are working in this repository's devcontainer, these are mostly already
provided. Use the project virtual environment and overlay setup shown below.

## Build

To run RViz/Gazebo inside the devcontainer, enable XHost forwarding first:

```bash
sudo -i xhost +local:
```

From workspace root:

```bash
source /opt/venv/bin/activate
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Run

`launch.py` starts, from static (non-xacro) URDF and SRDF files:

- `robot_state_publisher` (publishes `/robot_description`, which the robot's
	ros2_control controller manager also consumes),
- `move_group` (PILZ + OMPL pipelines) and this node,
- `moveit2_world_manager` and, when simulated, `gazebo_world_manager`,
- when `simulated:=true`: a headless Gazebo server with `world_file`, the `/clock`
	bridge and the robot spawned from the URDF under the model name `station`.

The robot controller is launched separately (`robot_controller` package) and is
configured and activated by this node. In simulation use the URDF with the
`gz_ros2_control` hardware plugin, on real hardware the URDF with the vendor
hardware interface.

Launch in simulation:

```bash
source /opt/venv/bin/activate
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch movement_controller launch.py \
	simulated:=true \
	urdf_file_path:=/abs/path/simulated_station.urdf \
	srdf_file_path:=/abs/path/station.srdf \
	world_file:=/abs/path/station.world
ros2 launch robot_controller simulated_robot_controller.launch.py
```

Launch against real hardware (e.g. a UR10e):

```bash
ros2 launch movement_controller launch.py \
	simulated:=false \
	urdf_file_path:=/abs/path/real_station.urdf \
	srdf_file_path:=/abs/path/station.srdf
ros2 launch robot_controller ur_robot_controller.launch.py ur_type:=ur10e robot_ip:=192.168.1.9
```

Launch arguments:

- `simulated` (`true`/`false`, default `true`) — Gazebo simulation vs. real
	hardware; drives `use_sim_time` of every node of this launch
- `urdf_file_path` (required) — absolute path of the static URDF
- `srdf_file_path` (required) — absolute path of the static SRDF
- `world_file` — Gazebo world (required when simulated); the world manager's
	world name is read from it
- `robot_controller_node_name` (default `robot_controller`) — robot controller node
	managed by this node
- `world_manager_config_file` (default `world_manager/config/world_manager.yaml`)
- `debug` (`true`/`false`, default `false`) — sets node log level to DEBUG

### GUIs (RViz and Gazebo)

`launch.py` starts no GUI (Gazebo runs headless). Start the GUIs on demand, in
another shell, while the launch is running:

```bash
source /opt/venv/bin/activate
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

- **Gazebo GUI** (simulation only) — attaches to the running Gazebo server; closing
	it does not stop the simulation:

	```bash
	ros2 run movement_controller gazebo_gui
	```

	It is `gz sim -g`; extra arguments are passed on (e.g. `-v 4`).
- **RViz** with the MoveIt motion planning plugin (`config/moveit.rviz`), using the
	same static URDF and SRDF as `launch.py`:

	```bash
	ros2 run movement_controller rviz_gui \
		urdf_file_path:=/abs/path/simulated_station.urdf \
		srdf_file_path:=/abs/path/station.srdf
	```

	Arguments: `urdf_file_path` and `srdf_file_path` (required, absolute paths) and
	`simulated` (`true`/`false`, default `true`; use `simulated:=false` with real
	hardware so RViz uses wall-clock time).

Both GUIs need a display: inside the devcontainer `DISPLAY` must be set and X access
granted on the host (`sudo -i xhost +local:`, see [Build](#build)). They must also see
the same middleware as the launch: the same `ROS_DOMAIN_ID` for RViz and, if set,
the same `GZ_PARTITION`/`GZ_IP` for the Gazebo GUI.

### Lifecycle Activation

The controller is a lifecycle node. After launch, configure and activate it:

```bash
ros2 lifecycle set /movement_controller configure
ros2 lifecycle set /movement_controller activate
```

Check state:

```bash
ros2 lifecycle get /movement_controller
```

`on_configure` reads and validates all constraint/OMPL parameters and builds the
`PlanningCoordinator` and the robot controller supervisor; `on_activate` first
configures (if needed) and activates the robot controller — the activation fails
with the robot controller's transition error if that fails — then waits for the
PILZ `plan_sequence_path` service and creates the action server, the session
services plus the MoveIt `execute_trajectory` action client. Deactivating and
cleaning up this node also deactivates and cleans up the robot controller.

## Robot Controller Supervision

While active, the node subscribes to `<robot_controller>/robot_state`
(`robot_controller/msg/RobotState`, latched) and watches the robot controller's
lifecycle state. A state other than `OPERATIONAL`, or the robot controller leaving
`active`, is a fault:

1. the running goal is aborted (its error message names the robot fault) and new
	goals are rejected,
2. the robot controller is deactivated,
3. `/fault` (`station_utils/msg/Fault`, latched) is published with `fault: true` and
	a description of the fault,
4. every `robot_controller_retry_period_s` the robot controller is activated again.
	A failed attempt updates the `/fault` message with the robot controller's
	transition error (`Unknown fault with robot controller` if none was reported);
	a successful one publishes `fault: false` and goals are accepted again.

The robot controller never changes its own lifecycle state; recovery from e.g. a
protective stop happens when the cause is resolved and the next re-activation
succeeds.

## Action Interface

### Goal

Action: `~/execute_trajectory` (`/movement_controller/execute_trajectory`)
Type: `movement_controller/action/ExecuteTrajectory`

Goal fields:

- `paths`: ordered list of `movement_controller/msg/TrajectoryPath`
- `session_id` (`string`): session ID from `in_session`; see
	[Movement Sessions](#movement-sessions). May be empty when no session is active.

### Result

- `success` (`bool`)
- `error_message` (`string`)
- `trajectory_paths_completed` (`string[]`)

### Feedback

- `status` (`string`)
- `trajectory_path_ids` (`string[]`)
- `motion_stamp` (`builtin_interfaces/Time`)

Status values published per execution group (see `FeedbackStatusEnum`):

- `executing` — emitted when a group starts executing
- `completed` — emitted when a group finishes

`motion_stamp` is taken from this node's clock (so it honours `use_sim_time`) at
the instant the transition is published, while the robot is still parked at the
group's start (`executing`) or end (`completed`) pose. Consumers that need the
robot pose at a transition must look it up in TF **at this stamp**: sampling
their own clock inside the feedback callback drifts by the feedback and service
round-trip and can slide into the next movement.

The stamp is only as good as the controller's "goal reached" signal. In
simulation, `robot_controller/config/ur/controllers.yaml` (referenced by the
simulation URDF's `gz_ros2_control` plugin) therefore does two things. It raises
gz_ros2_control's `position_proportional_gain` to 1.0, which cuts the tracking lag
from 80 ms to 8 ms. It also uses tight JTC goal tolerances (0.001 rad, stopped
below 0.01 rad/s, `goal_time` 1.0 s), so a group completes only once the arm has
actually settled on its end pose.

## TrajectoryPath Message

`TrajectoryPath.msg` fields (per path segment):

- `path_id` — UUID string expected
- `motion_type` — `LIN`, `PTP`, or `CIRC`
- `target_pose` — `geometry_msgs/PoseStamped`
- `blend_radius` (default `0.0`) — blend into the next path (LIN/CIRC groups)
- `cartesian_speed` (default `-1.0`) — cartesian speed for the selected link (LIN/CIRC)
- `cartesian_acceleration` (default `-1.0`) — cartesian acceleration for the selected link (LIN/CIRC)
- `joint_speed` (default `-1.0`) — joint speed (same value applies to all joints, PTP)
- `joint_acceleration` (default `-1.0`) — joint acceleration (same value applies to all joints, PTP)

Any non-positive speed/acceleration (`-1.0`, or `0.0`) means "unspecified":
the planner substitutes the node-level `default_cartesian_velocity` /
`default_cartesian_acceleration` (LIN/CIRC) or `default_rotational_velocity` /
`default_rotational_acceleration` (PTP).
- `tool_frame`
- `circ_type` — `interim` (waypoint on arc) or `center` (arc center), CIRC only
- `circ_point` — `geometry_msgs/Point`, CIRC only

The message also exposes string constants (`MOTION_TYPE_*`, `CIRC_TYPE_*`) for
convenience.

## Planning & Execution Model

- **Grouping** — `TrajectoryGrouper` splits the ordered paths into execution
	groups. PTP paths are always isolated into single-path groups; consecutive
	LIN/CIRC paths are grouped for blending based on `blend_radius`.
- **Routing** — `PlanningCoordinator` sends PTP groups to `OmplPlannerService`
	(collision-aware) and LIN/CIRC groups to `PilzPlannerService`
	(`plan_sequence_path`).
- **State chaining** — the live planning scene seeds the first group; each
	successful group's end state becomes the next group's start state.
- **Look-ahead** — planning runs asynchronously on a background thread and
	results are consumed via an iterator, so the next group can be planned while
	the current one is executing.
- **Execution** — each planned trajectory is sent to the MoveIt
	`execute_trajectory` action client and awaited with cancellation support.

## Movement Sessions

A session reserves the controller for one caller so that a sequence of
`execute_trajectory` goals cannot be interleaved by another caller. The new goal
rejection rule applies on top of the existing "one goal at a time" rule.

Services (private names, available only while the node is active):

- `~/in_session` (`movement_controller/srv/InSession`) — request
	`session_id`, `session_timeout_s`; response `success`, `error_message`,
	`session_id`, `session_timeout_s` (effective).
	- Empty `session_id` acquires a new session (uuid4). Fails if another session is
		active. Allowed while a session-less goal is executing.
	- Non-empty `session_id` extends that session: same ID, timeout restarted from
		the call (not accumulated). Fails for an unknown, wrong or expired ID; call
		again with an empty ID to acquire a new one.
	- `session_timeout_s`: `-1` = node parameter `session_timeout_s`; `> 0` =
		custom timeout; `0`, other negatives and non-finite values are rejected.
- `~/close_session` (`movement_controller/srv/CloseSession`) — request
	`session_id`; response `success`, `error_message`. Succeeds when no session is
	active; fails when a different session is active. A running goal is not
	cancelled.

Goal handling in `execute_trajectory`:

- No active session: any `session_id` (including empty) is accepted.
- Active session: only a goal with the matching `session_id` is accepted;
	otherwise it is rejected (the reason is logged on the server).
- Goals do not extend the session; cancelling is allowed for anyone.

Expiry is lazy and measured with the node clock (honours `use_sim_time`): the
deadline is checked on each `in_session`, `close_session` and goal request. A
running goal is not cancelled when its session expires. Deactivating the node
clears the session.

```bash
ros2 service call /movement_controller/in_session movement_controller/srv/InSession "{session_id: '', session_timeout_s: -1.0}"
ros2 service call /movement_controller/close_session movement_controller/srv/CloseSession "{session_id: '<id>'}"
```

Python clients in other packages can use `movement_controller.services.MovementSession`,
a transport-agnostic helper that acquires the session, extends it (60 s) before a
movement when fewer than 30 s remain, and releases it. The timeout and threshold
are keyword arguments (`timeout_s`, `extend_threshold_s`; defaults 60 s / 30 s). The caller injects its own
`in_session` / `close_session` call functions and a node-clock `now_s`; see
`tools_manager` and `localization` for usage.

## Quick Client Example

You can use the repository sandbox scripts from workspace root, for example:

```bash
python examples/linear_movement_with_constant_speed_and_blending.py
python examples/ptp_movement.py
python examples/circ_movement.py
```

These scripts submit `ExecuteTrajectory` goals to
`movement_controller/execute_trajectory` and print feedback/results. See the
`examples/` directory for more complete client patterns.

## Parameters

The node declares and validates these parameters:

- `moveit_group_name` (default `ur_manipulator`) — MoveIt 2 planning group
- `moveit_connection_timeout` (default `10.0`) — seconds to wait for the PILZ
	`plan_sequence_path` service during `on_activate`
- `session_timeout_s` (default `10.0`) — default movement session timeout in
	seconds (used when a caller sends `-1`); must be `> 0`
- `robot_controller_node_name` (default `robot_controller`) — robot controller
	node configured, activated and supervised by this node
- `robot_controller_retry_period_s` (default `5.0`) — period of the re-activation
	attempts of a faulted robot controller
- `robot_controller_transition_timeout_s` (default `45.0`) — timeout of one
	lifecycle transition of the robot controller (a UR activation starts the driver)
- Workspace bounding box (metres; `±1e9` sentinels = unconstrained):
	- `constraints.workspace.x_min`, `x_max`
	- `constraints.workspace.y_min`, `y_max`
	- `constraints.workspace.z_min`, `z_max`
- Orientation tolerances (radians; default `2π` = unconstrained):
	- `constraints.orientation.tolerance_x`
	- `constraints.orientation.tolerance_y`
	- `constraints.orientation.tolerance_z`
- Speed/acceleration caps (0..1 ratio; `0.0` = unconstrained). Goals whose paths
	exceed any cap are rejected:
	- `constraints.max_cartesian_speed`
	- `constraints.max_cartesian_acceleration`
	- `constraints.max_joint_speed`
	- `constraints.max_joint_acceleration`
- OMPL tuning (collision-aware PTP):
	- `ompl_planning_time` (default `5.0`) — `allowed_planning_time` (s)
	- `ompl_planning_attempts` (default `10`) — `num_planning_attempts`

Default speed/acceleration cap values are computed by the launch setup from the
strictest joint limits in `config/joint_limits.yaml` and the cartesian limits in
`config/pilz_cartesian_limits.yaml`, then passed to the node.

Per-joint position envelopes are enforced globally as C-space bounds: the launch
setup reads `config/joint_limits.yaml` and passes the
`robot_description_planning.joint_limits.<joint>.{min_position,max_position}`
values to `move_group`, so every planner (OMPL, PILZ) respects them without
adding per-request joint path constraints.

## Speed and Acceleration Notes

- Joint speed/acceleration are constrained by the strictest joint limits used in
	configuration.
- Cartesian speed behaviour depends on both translational and rotational
	components. If rotational limits are tight, observed translation speed may be
	lower than requested on mixed-rotation motions.
- MoveIt PILZ interfaces expose acceleration but not a separate deceleration
	setting in this flow; plan accordingly.

## Testing

Run package tests:

```bash
source /opt/venv/bin/activate
source /opt/ros/jazzy/setup.bash
source install/setup.bash

colcon test --packages-select movement_controller
colcon test-result --verbose
```

You can also run pytest directly for quick iteration:

```bash
python -m pytest src/movement_controller/tests/unit -v
python -m pytest src/movement_controller/tests/integration -v
```

## Troubleshooting

- Action server unavailable:
	- Ensure the lifecycle node is `active`.
	- Verify `move_group` and the robot controller launch (or Gazebo sim) started successfully.
- Activation fails with `Robot controller activation failed: ...`:
	- The robot controller's reason follows; e.g. a UR robot that is powered off,
		in a protective stop or not reachable. Fix the robot, then activate again.
- Goals rejected with `robot is not operational`:
	- Check `/fault`; the node retries the robot controller activation every
		`robot_controller_retry_period_s`.
- Planning fails with `CheckStartStateCollision ... contact(s) detected`:
	- The SRDF does not disable the collisions between links that touch in the
		URDF; generate the SRDF for the same robot cell as the URDF.
- Planning service unavailable:
	- Confirm the PILZ sequence service exists:
		`ros2 service list | grep plan_sequence_path`
	- Ensure `move_group` runs the `pilz_industrial_motion_planner` and `ompl`
		pipelines (configured by the launch file).
- No motion / immediate rejection:
	- Check path IDs are valid UUID strings.
	- Check `motion_type` values are valid (`LIN`, `PTP`, `CIRC`).
	- Validate goal values against configured workspace/orientation/speed
		constraints and joint C-space limits.
- Collision-aware PTP fails to plan:
	- Increase `ompl_planning_time` and/or `ompl_planning_attempts`.
- Cancellation behaviour:
	- The implementation includes a MoveIt workaround by publishing `"stop"` to
		`/trajectory_execution_event` due to known MoveIt cancellation limitations
		(see https://github.com/moveit/moveit2/issues/2808).

## License

BSD-3-Clause

