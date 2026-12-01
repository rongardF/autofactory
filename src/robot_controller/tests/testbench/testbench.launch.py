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
"""Robot controller testbench: movement controller stack plus the robot controller for ``robot_model``.

``robot_model:=simulated`` runs everything in a headless Gazebo simulation; a UR model
(e.g. ``ur10e``) connects to the real robot configured in ``real_station.urdf``.
Started by ``setup.sh``, which copies the assets into ``asset_dir`` first.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource


def _include(package: str, launch_file: str, arguments: dict[str, str]) -> IncludeLaunchDescription:
    path = Path(get_package_share_directory(package)) / 'launch' / launch_file
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items())


def launch_setup(context: LaunchContext) -> list:
    robot_model = context.launch_configurations['robot_model']
    assets = Path(context.launch_configurations['asset_dir'])
    simulated = robot_model == 'simulated'
    movement = {
        'simulated': 'true' if simulated else 'false',
        'urdf_file_path': str(assets / ('simulated_station.urdf' if simulated else 'real_station.urdf')),
        'srdf_file_path': str(assets / 'station.srdf'),
        'robot_controller_node_name': 'robot_controller',
    }
    if simulated:
        movement['world_file'] = str(assets / 'station.world')
    return [
        _include('movement_controller', 'launch.py', movement),
        _include('robot_controller', 'simulated_robot_controller.launch.py', {'node_name': 'robot_controller'})
        if simulated else
        _include('robot_controller', 'ur_robot_controller.launch.py',
                 {'ur_type': robot_model, 'node_name': 'robot_controller'}),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('robot_model', default_value='simulated', choices=['simulated', 'ur10e', 'ur10'],
                              description="'simulated' (Gazebo) or 'ur10e'/'ur10' (real robot)."),
        DeclareLaunchArgument('asset_dir', default_value='/tmp/station/tmp',
                              description='Folder with the testbench URDF, SRDF and world files.'),
        OpaqueFunction(function=launch_setup),
    ])
