# Copyright (c) 2026 Autofactory
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the {copyright_holder} nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

#
# Author: Ron Freimann
"""Movement controller launch: robot description, MoveIt, the movement controller and the world managers.

The robot description comes from static URDF and SRDF files (no xacro expansion at
launch time). With ``simulated:=true`` the Gazebo server, the ``/clock`` bridge and the
robot model (spawned from the same URDF under the name ``station``) are started too.

The robot controller (``robot_controller`` package) is launched separately; the
movement controller configures and activates it.
"""

from pathlib import Path
from xml.etree import ElementTree

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder

PACKAGE = 'movement_controller'
GAZEBO_MODEL_NAME = 'station'


def declare_arguments() -> list[DeclareLaunchArgument]:
    return [
        DeclareLaunchArgument(
            'simulated', default_value='true', choices=['true', 'false'],
            description='Simulation (Gazebo, sim time) or real hardware.'),
        DeclareLaunchArgument(
            'urdf_file_path',
            description='Absolute path of the static URDF (not xacro). Use the simulation URDF '
            '(gz_ros2_control) when simulated, the hardware URDF otherwise.'),
        DeclareLaunchArgument('srdf_file_path', description='Absolute path of the static SRDF (not xacro).'),
        DeclareLaunchArgument(
            'world_file', default_value='', description='Gazebo world file; required when simulated.'),
        DeclareLaunchArgument(
            'robot_controller_node_name', default_value='robot_controller',
            description='Name of the robot controller node managed by the movement controller.'),
        DeclareLaunchArgument(
            'world_manager_config_file',
            default_value=PathJoinSubstitution([FindPackageShare('world_manager'), 'config', 'world_manager.yaml']),
            description='Parameter file of the world manager nodes.'),
        DeclareLaunchArgument('debug', default_value='false', description='Log the movement controller at DEBUG.'),
    ]


def _is_true(value: str) -> bool:
    return value.strip().lower() in ('true', '1', 'yes', 'on')


def _existing_file(name: str, value: str) -> Path:
    path = Path(value)
    if not path.is_absolute() or not path.is_file():
        raise FileNotFoundError(f"Launch argument '{name}' must be an absolute path of an existing file: '{value}'")
    return path


def _xml_root_attribute(path: Path, tag: str, attribute: str) -> str:
    """Attribute of the first ``tag`` element (the root itself or one of its descendants)."""
    root = ElementTree.parse(path).getroot()
    element = root if root.tag == tag else root.find(f'.//{tag}')
    value = element.get(attribute) if element is not None else None
    if not value:
        raise ValueError(f"'{path}' has no <{tag} {attribute}=...>")
    return value


def _config_file(name: str) -> dict:
    path = Path(get_package_share_directory(PACKAGE)) / 'config' / name
    with path.open('r') as f:
        return yaml.safe_load(f) or {}


def load_speed_and_acceleration_constraints() -> dict:
    """Speed and acceleration caps of the movement controller.

    The joint caps are the strictest limits declared in ``config/joint_limits.yaml``; the
    cartesian caps come from ``config/pilz_cartesian_limits.yaml``.
    """
    joints = _config_file('joint_limits.yaml').get('joint_limits', {})
    velocities = [j['max_velocity'] for j in joints.values() if j.get('has_velocity_limits', False)]
    accelerations = [j['max_acceleration'] for j in joints.values() if j.get('has_acceleration_limits', False)]
    if not velocities or not accelerations:
        raise ValueError('config/joint_limits.yaml declares no joint velocity or acceleration limits')
    cartesian = _config_file('pilz_cartesian_limits.yaml').get('cartesian_limits')
    if cartesian is None:
        raise KeyError("config/pilz_cartesian_limits.yaml has no 'cartesian_limits'")
    return {
        'constraints.max_cartesian_speed': cartesian.get('max_trans_vel', 1.0),
        'constraints.max_cartesian_acceleration': cartesian.get('max_trans_acc', 2.25),
        'constraints.max_joint_speed': min(velocities),
        'constraints.max_joint_acceleration': min(accelerations),
    }


def load_joint_position_limits() -> dict:
    """``robot_description_planning`` joint position limits of move_group from ``config/joint_limits.yaml``.

    These per-joint limits bound the planning state space of every planner (OMPL, PILZ);
    only joints with ``has_position_limits: true`` are emitted.
    """
    params: dict = {}
    for name, limits in _config_file('joint_limits.yaml').get('joint_limits', {}).items():
        if not limits.get('has_position_limits', False):
            continue
        if 'min_position' not in limits or 'max_position' not in limits:
            raise KeyError(f"Joint '{name}' declares has_position_limits but lacks min_position/max_position")
        prefix = f'robot_description_planning.joint_limits.{name}'
        params[f'{prefix}.has_position_limits'] = True
        params[f'{prefix}.min_position'] = float(limits['min_position'])
        params[f'{prefix}.max_position'] = float(limits['max_position'])
    return params


def build_moveit_config(urdf_file: Path, srdf_file: Path):
    """MoveIt configuration from the static URDF/SRDF and this package's MoveIt config files."""
    return (
        MoveItConfigsBuilder(robot_name=_xml_root_attribute(urdf_file, 'robot', 'name'), package_name=PACKAGE)
        .robot_description(file_path=str(urdf_file))
        .robot_description_semantic(file_path=str(srdf_file))
        .pilz_cartesian_limits()
        .planning_pipelines(
            default_planning_pipeline='pilz_industrial_motion_planner',
            pipelines=['pilz_industrial_motion_planner', 'ompl'],
        )
        .to_moveit_configs()
    )


def simulation_actions(context: LaunchContext, urdf_file: Path, world_name: str) -> list:
    """Gazebo server (headless), /clock bridge and the robot model spawned from the URDF."""
    world_file = _existing_file('world_file', context.launch_configurations['world_file'])
    actions: list = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
            launch_arguments={'gz_args': f'-s -r --headless-rendering -v 4 {world_file}'}.items(),
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='gz_ros_bridge_clock',
            arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
            output='screen',
        ),
        # gz_ros2_control in the model waits for /robot_description from robot_state_publisher.
        Node(
            package='ros_gz_sim',
            executable='create',
            output='screen',
            arguments=['-world', world_name, '-file', str(urdf_file), '-name', GAZEBO_MODEL_NAME,
                       '-allow_renaming', 'false'],
        ),
    ]
    return actions


def launch_setup(context: LaunchContext) -> list:
    simulated = _is_true(context.launch_configurations['simulated'])
    urdf_file = _existing_file('urdf_file_path', context.launch_configurations['urdf_file_path'])
    srdf_file = _existing_file('srdf_file_path', context.launch_configurations['srdf_file_path'])
    debug = _is_true(context.launch_configurations['debug'])

    moveit_config = build_moveit_config(urdf_file, srdf_file)
    sim_time = {'use_sim_time': simulated}

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='both',
        parameters=[moveit_config.robot_description, sim_time],
    )
    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            moveit_config.to_dict(),
            load_joint_position_limits(),
            {**sim_time, 'publish_robot_description_semantic': True},
        ],
    )
    movement_controller = Node(
        package=PACKAGE,
        executable='movement_controller',
        name='movement_controller',
        output='screen',
        arguments=['--ros-args', '--log-level', 'DEBUG' if debug else 'INFO'],
        parameters=[
            load_speed_and_acceleration_constraints(),
            {**sim_time, 'robot_controller_node_name': context.launch_configurations['robot_controller_node_name']},
        ],
    )

    world_name = ''
    if simulated:
        world_name = _xml_root_attribute(
            _existing_file('world_file', context.launch_configurations['world_file']), 'world', 'name')
    world_managers = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('world_manager'), 'launch', 'world_manager.launch.py'])),
        launch_arguments={
            'simulated': 'true' if simulated else 'false',
            'world_name': world_name or 'default',
            'config_file': context.launch_configurations['world_manager_config_file'],
        }.items(),
    )

    actions = [robot_state_publisher, move_group, movement_controller, world_managers]
    if simulated:
        actions += simulation_actions(context, urdf_file, world_name)
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(declare_arguments() + [OpaqueFunction(function=launch_setup)])
