# Copyright (c) 2026, Autofactory
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# 1. Redistributions of source code must retain the above copyright notice,
#    this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in the
#    documentation and/or other materials provided with the distribution.
# 3. Neither the name of the copyright holder nor the names of its
#    contributors may be used to endorse or promote products derived from
#    this software without specific prior written permission.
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
"""Launch the UniversalRobotsRobotController (unconfigured; the movement controller configures and activates it).

On activation the node starts the UR driver nodes of ``ur_nodes.launch.py`` with the driver
arguments below and stops them on deactivation.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.parameter_descriptions import ParameterValue

UR_TYPES = [
    'ur3', 'ur5', 'ur10', 'ur3e', 'ur5e', 'ur7e', 'ur10e', 'ur12e', 'ur16e', 'ur8long', 'ur15', 'ur18', 'ur20', 'ur30',
]

# name, default, type, description
ARGUMENTS: list[tuple[str, str, type, str]] = [
    ('robot_ip', '192.168.1.9', str, 'IP address of the robot; must match robot_ip in the URDF ros2_control tag.'),
    ('flange_frame', 'tool0', str, 'Frame the payload is configured in.'),
    ('activation_timeout_s', '30.0', float, 'Time for the driver to start and report the robot status in s.'),
    ('controllers_file', '', str, 'ros2_control controllers file; empty = ur_robot_driver default.'),
    ('update_rate_config_file', '', str, 'Controller manager update rate file; empty = default of ur_type.'),
    ('tf_prefix', '', str, 'tf_prefix substituted into the controllers file.'),
    ('controller_spawner_timeout', '10', int, 'Controller spawner timeout in s.'),
    ('initial_joint_controller', 'joint_trajectory_controller', str, 'Initially loaded motion controller.'),
    ('activate_joint_controller', 'true', bool, 'Activate the initial motion controller.'),
    ('use_tool_communication', 'false', bool, 'Start the tool communication bridge (e-Series only).'),
    ('tool_device_name', '/tmp/ttyUR', str, 'Tool communication device.'),
    ('tool_tcp_port', '54321', int, 'Tool communication TCP port.'),
]


def generate_launch_description() -> LaunchDescription:
    """Declare the arguments and the robot controller node."""
    parameters = {'use_sim_time': False, 'ur_type': LaunchConfiguration('ur_type')}
    parameters.update({
        name: ParameterValue(LaunchConfiguration(name), value_type=value_type)
        for name, _, value_type, _ in ARGUMENTS
    })
    node = LifecycleNode(
        package='robot_controller',
        executable='ur_robot_controller',
        name=LaunchConfiguration('node_name'),
        namespace='',
        output='screen',
        parameters=[parameters],
        arguments=['--ros-args', '--log-level',
                   IfElseSubstitution(LaunchConfiguration('debug'), if_value='DEBUG', else_value='INFO')],
    )
    return LaunchDescription([
        DeclareLaunchArgument('ur_type', choices=UR_TYPES,
                              description='UR model; verified against the robot on activation.'),
        DeclareLaunchArgument('node_name', default_value='robot_controller', description='Name of the node.'),
        DeclareLaunchArgument('debug', default_value='false', choices=['true', 'false'],
                              description='Log at DEBUG level.'),
        *(DeclareLaunchArgument(name, default_value=default, description=description)
          for name, default, _, description in ARGUMENTS),
        node,
    ])
