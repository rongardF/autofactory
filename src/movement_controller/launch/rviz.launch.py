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
"""RViz with the MoveIt motion planning plugin for the robot described by static URDF/SRDF files."""

import importlib.util
from pathlib import Path

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

_spec = importlib.util.spec_from_file_location('movement_controller_launch', Path(__file__).with_name('launch.py'))
_mc_launch = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_mc_launch)


def launch_setup(context: LaunchContext) -> list:
    urdf_file = _mc_launch._existing_file('urdf_file_path', context.launch_configurations['urdf_file_path'])
    srdf_file = _mc_launch._existing_file('srdf_file_path', context.launch_configurations['srdf_file_path'])
    moveit_config = _mc_launch.build_moveit_config(urdf_file, srdf_file)
    return [
        Node(
            package='rviz2',
            executable='rviz2',
            output='log',
            arguments=['-d', PathJoinSubstitution([FindPackageShare('movement_controller'), 'config', 'moveit.rviz'])],
            parameters=[
                moveit_config.robot_description,
                moveit_config.robot_description_semantic,
                moveit_config.robot_description_kinematics,
                moveit_config.planning_pipelines,
                moveit_config.joint_limits,
                {'use_sim_time': _mc_launch._is_true(context.launch_configurations['simulated'])},
            ],
        )
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('urdf_file_path', description='Absolute path of the static URDF.'),
        DeclareLaunchArgument('srdf_file_path', description='Absolute path of the static SRDF.'),
        DeclareLaunchArgument('simulated', default_value='true', choices=['true', 'false'],
                              description='Use the simulation clock.'),
        OpaqueFunction(function=launch_setup),
    ])
