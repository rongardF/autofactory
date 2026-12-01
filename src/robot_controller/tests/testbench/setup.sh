#!/usr/bin/env bash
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
#
# Prepare the assets and launch the robot controller testbench.
#
# Copies the repository's assets/models to /tmp/station/object_models, the station
# URDFs and SRDF from ./assets and the repository's assets/station.world to ASSET_DIR,
# and runs testbench.launch.py (movement controller stack + robot controller):
#
#   ./setup.sh             # simulated robot in a headless Gazebo
#   ./setup.sh ur10e       # real UR10e (IP and hardware parameters from real_station.urdf)
#   ASSET_DIR=/tmp/other ./setup.sh
#
# GUIs (in another shell): ros2 run movement_controller gazebo_gui
#                          ros2 run movement_controller rviz_gui urdf_file_path:=... srdf_file_path:=...

set -euo pipefail

ROBOT_MODEL="${1:-simulated}"
case "${ROBOT_MODEL}" in
    simulated|ur10e|ur10) ;;
    *) echo "Unknown robot_model '${ROBOT_MODEL}', expected 'simulated', 'ur10e' or 'ur10'" >&2; exit 1 ;;
esac

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/../../../.." && pwd)"
ASSET_DIR="${ASSET_DIR:-/tmp/station/tmp}"
MODELS_DIR=/tmp/station/object_models

# Environment (setup scripts are not 'set -u' safe)
set +u
if [[ -z "${VIRTUAL_ENV:-}" && -f /opt/venv/bin/activate ]]; then
    source /opt/venv/bin/activate
fi
source /opt/ros/jazzy/setup.bash
source "${WORKSPACE_DIR}/install/setup.bash"
set -u

mkdir -p "${MODELS_DIR}"
cp -r "${WORKSPACE_DIR}/assets/models/." "${MODELS_DIR}/"

mkdir -p "${ASSET_DIR}"
cp "${SCRIPT_DIR}"/assets/{real_station.urdf,simulated_station.urdf,station.srdf} "${ASSET_DIR}/"
cp "${WORKSPACE_DIR}/assets/station.world" "${ASSET_DIR}/"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"

echo "Assets copied to ${ASSET_DIR} (robot_model=${ROBOT_MODEL}, ROS_DOMAIN_ID=${ROS_DOMAIN_ID})"
exec ros2 launch "${SCRIPT_DIR}/testbench.launch.py" robot_model:="${ROBOT_MODEL}" asset_dir:="${ASSET_DIR}"
