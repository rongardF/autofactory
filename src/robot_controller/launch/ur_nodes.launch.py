# Copyright (c) 2021 PickNik, Inc.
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
# Author: Denis Stogl
"""Universal Robots driver nodes, started on activation and stopped on deactivation by the UR robot controller.

The robot description is not handled here: ``ros2_control_node`` receives it on the
``/robot_description`` topic published by ``robot_state_publisher`` (movement
controller launch), whose static URDF also holds the hardware interface parameters
(robot IP, ports, headless mode, ...).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare

UR_TYPES = [
    'ur3', 'ur5', 'ur10', 'ur3e', 'ur5e', 'ur7e', 'ur10e', 'ur12e', 'ur16e', 'ur8long', 'ur15', 'ur18', 'ur20', 'ur30',
]

ALWAYS_ACTIVE_CONTROLLERS = [
    'joint_state_broadcaster',
    'io_and_status_controller',
    'speed_scaling_state_broadcaster',
    'force_torque_sensor_broadcaster',
    'tcp_pose_broadcaster',
    'ur_configuration_controller',
]
MOTION_CONTROLLERS = [
    'joint_trajectory_controller',
    'forward_velocity_controller',
    'forward_position_controller',
    'forward_effort_controller',
    'force_mode_controller',
    'passthrough_trajectory_controller',
    'freedrive_mode_controller',
    'tool_contact_controller',
]
INITIAL_JOINT_CONTROLLERS = [
    'joint_trajectory_controller',
    'forward_velocity_controller',
    'forward_position_controller',
    'freedrive_mode_controller',
    'passthrough_trajectory_controller',
    'motion_primitive_forward_controller',
]


def launch_setup(context):
    robot_ip = LaunchConfiguration('robot_ip')
    controllers_file = LaunchConfiguration('controllers_file')
    controller_spawner_timeout = LaunchConfiguration('controller_spawner_timeout')
    initial_joint_controller = LaunchConfiguration('initial_joint_controller').perform(context)
    activate_joint_controller = LaunchConfiguration('activate_joint_controller').perform(context)

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            LaunchConfiguration('update_rate_config_file'),
            # The URDF configures a blocking read: the control loop follows the robot's cycle
            # instead of sleeping, so overruns are expected and not reported.
            {
                'hardware_synchronization.expect_blocking_read_write': True,
                'overruns.print_warnings': False,
            },
            # tf_prefix is substituted into the controllers file
            ParameterFile(controllers_file, allow_substs=True),
        ],
        output='screen',
    )

    dashboard_client = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ur_robot_driver'), 'launch', 'ur_dashboard_client.launch.py'])
        ),
        launch_arguments={'robot_ip': robot_ip}.items(),
    )

    robot_state_helper = Node(
        package='ur_robot_driver',
        executable='robot_state_helper',
        name='ur_robot_state_helper',
        output='screen',
        parameters=[{'headless_mode': True}, {'robot_ip': robot_ip}],
    )

    tool_communication = ExecuteProcess(
        name='ur_tool_comm',
        condition=IfCondition(LaunchConfiguration('use_tool_communication')),
        cmd=[
            PathJoinSubstitution(
                [FindPackagePrefix('ur_client_library'), 'lib', 'ur_client_library', 'tool_communication.py']
            ),
            robot_ip,
            '--tcp-port',
            LaunchConfiguration('tool_tcp_port'),
            '--device-name',
            LaunchConfiguration('tool_device_name'),
        ],
        output='screen',
    )

    urscript_interface = Node(
        package='ur_robot_driver',
        executable='urscript_interface',
        parameters=[{'robot_ip': robot_ip}],
        output='screen',
    )

    controller_stopper = Node(
        package='ur_robot_driver',
        executable='controller_stopper_node',
        name='controller_stopper',
        output='screen',
        emulate_tty=True,
        parameters=[
            {'headless_mode': True},
            {'joint_controller_active': LaunchConfiguration('activate_joint_controller')},
            {'consistent_controllers': ALWAYS_ACTIVE_CONTROLLERS},
        ],
    )

    trajectory_until = Node(
        package='ur_robot_driver',
        executable='trajectory_until_node',
        name='trajectory_until_node',
        output='screen',
        remappings=[
            ('/motion_controller/follow_joint_trajectory', f'/{initial_joint_controller}/follow_joint_trajectory'),
        ],
    )

    def controller_spawner(controllers: list[str], active: bool) -> Node:
        return Node(
            package='controller_manager',
            executable='spawner',
            parameters=[{'verify_payload_on_set': True}, ParameterFile(controllers_file, allow_substs=True)],
            arguments=['--controller-manager', '/controller_manager',
                       '--controller-manager-timeout', controller_spawner_timeout]
            + ([] if active else ['--inactive'])
            + controllers,
        )

    controllers_active = list(ALWAYS_ACTIVE_CONTROLLERS)
    controllers_inactive = list(MOTION_CONTROLLERS)
    if activate_joint_controller == 'true':
        controllers_active.append(initial_joint_controller)
        if initial_joint_controller in controllers_inactive:
            controllers_inactive.remove(initial_joint_controller)

    return [
        control_node,
        dashboard_client,
        robot_state_helper,
        tool_communication,
        urscript_interface,
        controller_stopper,
        trajectory_until,
        controller_spawner(controllers_active, active=True),
        controller_spawner(controllers_inactive, active=False),
    ]


def generate_launch_description() -> LaunchDescription:
    declared_arguments = [
        DeclareLaunchArgument('ur_type', choices=UR_TYPES, description='Model of the UR robot.'),
        DeclareLaunchArgument('robot_ip', description='IP address by which the robot can be reached.'),
        DeclareLaunchArgument(
            'controllers_file',
            default_value=PathJoinSubstitution([FindPackageShare('ur_robot_driver'), 'config', 'ur_controllers.yaml']),
            description='YAML file with the controllers configuration.',
        ),
        DeclareLaunchArgument(
            'update_rate_config_file',
            default_value=[
                PathJoinSubstitution([FindPackageShare('ur_robot_driver'), 'config']),
                '/',
                LaunchConfiguration('ur_type'),
                '_update_rate.yaml',
            ],
            description='YAML file with the controller manager update rate.',
        ),
        DeclareLaunchArgument(
            'tf_prefix',
            default_value='',
            description='tf_prefix of the joint names, substituted into the controllers file.',
        ),
        DeclareLaunchArgument(
            'controller_spawner_timeout', default_value='10', description='Timeout used when spawning controllers.'
        ),
        DeclareLaunchArgument(
            'initial_joint_controller',
            default_value='joint_trajectory_controller',
            choices=INITIAL_JOINT_CONTROLLERS,
            description='Initially loaded robot controller.',
        ),
        DeclareLaunchArgument(
            'activate_joint_controller', default_value='true', description='Activate loaded joint controller.'
        ),
        DeclareLaunchArgument(
            'use_tool_communication', default_value='false', description='Only available for e series!'
        ),
        DeclareLaunchArgument(
            'tool_device_name',
            default_value='/tmp/ttyUR',
            description='File descriptor that will be generated for the tool communication device.',
        ),
        DeclareLaunchArgument(
            'tool_tcp_port',
            default_value='54321',
            description="Remote port that will be used for bridging the tool's serial device.",
        ),
    ]
    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
