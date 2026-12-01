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
"""Launch the SimulatedRobotController (unconfigured; the movement controller configures and activates it).

Gazebo, the robot model and its controller manager are started by the movement controller launch.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """Declare the arguments and the robot controller node."""
    node = LifecycleNode(
        package='robot_controller',
        executable='simulated_robot_controller',
        name=LaunchConfiguration('node_name'),
        namespace='',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'flange_frame': LaunchConfiguration('flange_frame'),
            'controller_manager_timeout_s': ParameterValue(
                LaunchConfiguration('controller_manager_timeout_s'), value_type=float),
        }],
        arguments=['--ros-args', '--log-level',
                   IfElseSubstitution(LaunchConfiguration('debug'), if_value='DEBUG', else_value='INFO')],
    )
    return LaunchDescription([
        DeclareLaunchArgument('node_name', default_value='robot_controller', description='Name of the node.'),
        DeclareLaunchArgument('debug', default_value='false', choices=['true', 'false'],
                              description='Log at DEBUG level.'),
        DeclareLaunchArgument('flange_frame', default_value='tool0',
                              description='Frame the payload is configured in.'),
        DeclareLaunchArgument('controller_manager_timeout_s', default_value='30.0',
                              description='Time to wait for the simulation controller manager on activation in s.'),
        node,
    ])
