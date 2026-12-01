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
"""Localization testbench launch.

Brings up, in one launch:

- the movement controller stack (headless Gazebo with the repository's
  ``assets/station.world``, ``move_group``, the ``movement_controller`` and the world
  managers) with ``urdf/station.urdf`` / ``srdf/station.srdf`` (generated from the
  repository's ``assets/station.urdf.xacro`` / ``assets/station.srdf.xacro``);
- the simulated robot controller supervised by the movement controller;
- the simulated ``basler_camera``;
- the ``mock_product`` model, spawned at ``MOCK_PRODUCT_POSE`` in the world;
- the ``mock_localizer`` lifecycle node.

Only the ``station_workplace`` interface is not launched; the notebook
``testbench.ipynb`` mocks it. All lifecycle nodes start Unconfigured; drive them from
the notebook. Normally started with ``setup.sh``, which also copies the object models
to ``/tmp/station/object_models``.

GUIs are started separately: ``ros2 run movement_controller gazebo_gui`` and
``ros2 run movement_controller rviz_gui urdf_file_path:=<urdf/station.urdf> srdf_file_path:=<srdf/station.srdf>``.
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

HERE = Path(__file__).resolve().parent
WORLD_FILE = HERE.parents[3] / 'assets' / 'station.world'
# Must match the world name in WORLD_FILE
WORLD_NAME = 'lab'
MOCK_PRODUCT_FILE = '/tmp/station/object_models/mock_product/model.sdf'
# Pose of the mock_product model in the world (x, y, z), resting on top of the conveyor
# (z = conveyor height); the notebook's CARRIER_POSE matches it
MOCK_PRODUCT_POSE = ('0.85', '0.25', '0.865')


def _include(package: str, launch_file: str, arguments: dict) -> GroupAction:
    """Include a package launch file, scoped so its declared arguments do not leak."""
    return GroupAction(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([FindPackageShare(package), 'launch', launch_file])
                ),
                launch_arguments=arguments.items(),
            )
        ],
        scoped=True,
    )


def generate_launch_description() -> LaunchDescription:
    """Start the movement controller stack, the robot controller, the camera and the localizer."""
    # Also starts Gazebo and the world managers; the world name is read from the world file.
    movement_controller = _include('movement_controller', 'launch.py', {
        'simulated': 'true',
        'urdf_file_path': str(HERE / 'urdf' / 'station.urdf'),
        'srdf_file_path': str(HERE / 'srdf' / 'station.srdf'),
        'world_file': str(WORLD_FILE),
        'robot_controller_node_name': 'robot_controller',
    })
    robot_controller = _include('robot_controller', 'simulated_robot_controller.launch.py', {
        'node_name': 'robot_controller',
    })
    cameras = _include('cameras', 'cameras.launch.py', {'simulated': 'true'})
    # Waits for the world's create service, so it can start together with Gazebo
    mock_product = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-world', WORLD_NAME, '-file', MOCK_PRODUCT_FILE, '-name', 'mock_product',
                   '-x', MOCK_PRODUCT_POSE[0], '-y', MOCK_PRODUCT_POSE[1], '-z', MOCK_PRODUCT_POSE[2]],
    )
    localizer = _include('localization', 'mock_localizer.launch.py', {
        'use_sim_time': 'true',
    })

    return LaunchDescription([movement_controller, robot_controller, cameras, mock_product, localizer])
