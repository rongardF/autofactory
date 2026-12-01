# robot_controller

ROS 2 Jazzy package with one lifecycle node per robot vendor. A robot controller
starts and supervises the software that talks to the robot, reports the robot
state while it is active and configures the payload attached to the flange.

| Node (executable) | Robot | Launch file |
|---|---|---|
| `SimulatedRobotController` (`simulated_robot_controller`) | Robot simulated in Gazebo with `gz_ros2_control` | `simulated_robot_controller.launch.py` |
| `UniversalRobotsRobotController` (`ur_robot_controller`) | Universal Robots arm via `ur_robot_driver` (`ur3`, `ur5`, `ur10`, `ur3e`, `ur5e`, `ur7e`, `ur10e`, `ur12e`, `ur16e`, `ur8long`, `ur15`, `ur18`, `ur20`, `ur30`) | `ur_robot_controller.launch.py` |

The robot controller is configured, activated and supervised by the
`movement_controller` node; it never changes its own lifecycle state.

## Interfaces

All interfaces are private to the node (`/<node_name>/...`).

| Name | Type | Available | Purpose |
|---|---|---|---|
| `~/robot_state` | `robot_controller/msg/RobotState` (reliable, transient local) | while active | Robot state, published on every change |
| `~/set_payload` | `robot_controller/srv/SetPayload` | while active | Configure the payload |
| `~/simulated_robot_error` | `robot_controller/srv/SimulatedRobotError` | configure → cleanup, `SimulatedRobotController` only | Inject a robot state |

`RobotState.state` is one of:

| State | Meaning |
|---|---|
| `OPERATIONAL` | The robot accepts motion commands |
| `CONNECTION_LOSS` | No connection to the robot or its driver is not running |
| `STOPPED` | Stopped by the robot: protective/safeguard/emergency stop, powered off, program not running |
| `ERROR` | Robot fault, safety violation or an unknown condition |

`RobotState.description` names the reason, e.g. `safety_mode=PROTECTIVE_STOP`.

### Payload

`SetPayload` takes a `geometry_msgs/InertiaStamped` (mass, center of mass and the
inertia tensor about the center of mass, all expressed in `header.frame_id`) and a
`transition_time` over which the robot ramps its dynamics model to the new payload
(0 = immediately; useful when the real load changes gradually, e.g. while lifting
a part, to avoid false protective stops).

The frame must be rigidly attached to the flange (e.g. `tool0` or a tool TCP
frame); an empty `frame_id` means the flange frame (parameter `flange_frame`). The
robot controller transforms the center of mass to the flange frame via TF and
rotates the inertia tensor into its axes (`R·I·Rᵀ`).

- UR: forwarded to `io_and_status_controller/set_payload` (CoG relative to the tool
	flange, inertia about the CoG with flange-aligned axes).
- Simulated: the request is validated (mass ≥ 0, finite values, frame resolvable)
	and accepted; there is no hardware to configure.

## Lifecycle

| Transition | Behaviour |
|---|---|
| configure | Builds the frozen configuration from the parameters and the internal clients |
| activate | Brings the robot up (see below); fails with a transition error unless the robot is `OPERATIONAL`; then creates `~/robot_state` and `~/set_payload` |
| deactivate | Removes `~/robot_state` and `~/set_payload`, stops the vendor services |
| cleanup / shutdown | Releases the configuration and the internal clients |

### UniversalRobotsRobotController

On activation the node starts `launch/ur_nodes.launch.py`
(`ros2_control_node`, dashboard client, robot state helper, URScript interface,
controller stopper, trajectory-until node, optional tool communication and the
controller spawners) and then:

1. waits for the dashboard client and verifies the robot model: the dashboard
	reports the base model (e.g. `UR10`), the series follows from the PolyScope
	major version (3 = CB3, 5 = e-Series, 10 = PolyScope X),
2. waits for `io_and_status_controller/{robot_mode,safety_mode,robot_program_running}`,
3. restarts the external control program (`resend_robot_program`, headless mode) if
	the robot is running with a normal safety state and only the program is not
	running. Powering on, releasing the brakes and unlocking a protective stop are
	**never** automated,
4. maps the status to a robot state (below).

Deactivation stops the driver launch. The robot description comes from the
`/robot_description` topic (`robot_state_publisher` of the movement controller
launch); the static URDF holds the hardware interface parameters (robot IP,
ports, `headless_mode`, ...), so `robot_ip` must match it. The URDF must also use
a blocking read (`non_blocking_read` = `false`, as in `xacro/ur/ur_robot.urdf.xacro`):
`ros2_control_node` is started without its own sleep and follows the robot's cycle.

While active, the robot state follows the status topics, a periodic dashboard
probe (`get_robot_mode`) and the driver process. A lost RTDE connection does not
change the status topics (the driver keeps the last values), so connection loss
is detected by the dashboard probe, `robot_program_running` and the driver exiting.

| State | Condition (priority CONNECTION_LOSS > ERROR > STOPPED) |
|---|---|
| `CONNECTION_LOSS` | dashboard probe fails, `robot_mode=DISCONNECTED`, driver exited, or a status value not received |
| `ERROR` | `safety_mode` ∈ {VIOLATION, FAULT, RECOVERY, VALIDATE_JOINT_ID, UNDEFINED_SAFETY_MODE}, `robot_mode` ∈ {NO_CONTROLLER, UPDATING_FIRMWARE}, or unknown values |
| `STOPPED` | `safety_mode` ∈ {PROTECTIVE_STOP, SAFEGUARD_STOP, AUTOMATIC_MODE_SAFEGUARD_STOP, SYSTEM_THREE_POSITION_ENABLING_STOP, SYSTEM_EMERGENCY_STOP, ROBOT_EMERGENCY_STOP}, `robot_mode` ∈ {POWER_OFF, IDLE, POWER_ON, BOOTING, CONFIRM_SAFETY, BACKDRIVE}, or the program is not running |
| `OPERATIONAL` | `robot_mode=RUNNING`, `safety_mode` ∈ {NORMAL, REDUCED}, program running and the dashboard reachable |

Not verified without a robot or URSim: the model check (notably UR7e/UR12e/UR8long
naming), `resend_robot_program` (e-Series may require remote control mode) and the
connection-loss timing.

### SimulatedRobotController

Gazebo, the robot model and the controller manager (`gz_ros2_control`) are started
by the movement controller launch. On activation the node waits for the
controller manager and loads, configures and activates `controllers`
(`joint_state_broadcaster`, `joint_trajectory_controller`); on deactivation it
deactivates them.

Faults cannot be detected in simulation, so the robot is `OPERATIONAL` unless a
state is injected with `~/simulated_robot_error`. An injected state is reported on
`~/robot_state` while active and makes every activation fail until the service is
called with `OPERATIONAL`.

```bash
ros2 service call /robot_controller/simulated_robot_error robot_controller/srv/SimulatedRobotError "{state: 2, description: 'protective stop'}"
ros2 service call /robot_controller/simulated_robot_error robot_controller/srv/SimulatedRobotError "{state: 0}"
```

## Launch

One launch file per vendor; each starts the robot controller node unconfigured
(the movement controller configures and activates it):

```bash
ros2 launch robot_controller simulated_robot_controller.launch.py
ros2 launch robot_controller ur_robot_controller.launch.py ur_type:=ur10e robot_ip:=192.168.1.9
```

| Launch file | Arguments (default) |
|---|---|
| `simulated_robot_controller.launch.py` | `node_name` (`robot_controller`), `debug` (`false`), `flange_frame` (`tool0`), `controller_manager_timeout_s` (`30.0`) |
| `ur_robot_controller.launch.py` | `ur_type` (required), `node_name`, `debug`, `robot_ip` (`192.168.1.9`), `flange_frame`, `activation_timeout_s` (`30.0`), and the driver arguments passed to `ur_nodes.launch.py`: `controllers_file`, `update_rate_config_file`, `tf_prefix`, `controller_spawner_timeout`, `initial_joint_controller`, `activate_joint_controller`, `use_tool_communication`, `tool_device_name`, `tool_tcp_port` |

`ur_nodes.launch.py` holds the UR driver nodes; it is started and stopped by the
UR robot controller node and is not meant to be launched directly.

## Parameters

Common: `flange_frame` (`tool0`), `tf_timeout_s` (`1.0`), `service_timeout_s` (`5.0`).
Parameters without a launch argument keep their defaults.

Simulated: `controller_manager_name` (`/controller_manager`),
`controller_manager_timeout_s` (`30.0`), `controllers`.

UR: `ur_type`, `robot_ip`, `controllers_file` and
`update_rate_config_file` (empty = driver defaults), `tf_prefix`, `controller_spawner_timeout`
(`10`), `initial_joint_controller` (`joint_trajectory_controller`),
`activate_joint_controller` (`true`), `use_tool_communication` (`false`),
`tool_device_name`, `tool_tcp_port`, `activation_timeout_s` (`30.0`),
`dashboard_probe_period_s` (`1.0`), `dashboard_probe_timeout_s` (`2.0`).

## Configuration

`config/ur/controllers.yaml` is the ros2_control configuration of the simulated UR
(`gz_ros2_control`); the simulation URDF references it by its installed path.

## Testbench

`tests/testbench` holds a Jupyter testbench (`testbench.ipynb`) with static copies
of the station description (`real_station.urdf`, `simulated_station.urdf`,
`station.srdf`, generated from the repository's `assets/station.{urdf,srdf}.xacro`);
the world is the repository's `assets/station.world`:

```bash
src/robot_controller/tests/testbench/setup.sh            # simulated robot (headless Gazebo)
src/robot_controller/tests/testbench/setup.sh ur10e      # real UR10e from real_station.urdf
```

The script copies `assets/models` to `/tmp/station/object_models`, the description
files and the world to `/tmp/station/tmp`, and launches the movement
controller stack together with the robot controller; the notebook brings the
nodes up, moves a 10 x 10 cm square, injects and clears a simulated fault and
tears everything down.

## Tests

```bash
python -m pytest src/robot_controller/tests/unit -q
python -m pytest src/robot_controller/tests/integration -q   # headless Gazebo, ~40 s
```

## License

BSD-3-Clause
