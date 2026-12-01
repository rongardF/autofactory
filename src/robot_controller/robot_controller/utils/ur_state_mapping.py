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
"""Map the status reported by a Universal Robots driver to a vendor-neutral robot state."""

from __future__ import annotations

from robot_controller.enums.robot_state_enum import RobotStateEnum
from robot_controller.enums.ur_robot_mode_enum import UrRobotModeEnum
from robot_controller.enums.ur_safety_mode_enum import UrSafetyModeEnum
from robot_controller.models.robot_status_dto import RobotStatusDTO
from robot_controller.models.ur_status_snapshot_dto import UrStatusSnapshotDTO

OPERATIONAL_SAFETY_MODES = frozenset({UrSafetyModeEnum.NORMAL, UrSafetyModeEnum.REDUCED})

STOPPED_SAFETY_MODES = frozenset({
    UrSafetyModeEnum.PROTECTIVE_STOP,
    UrSafetyModeEnum.SAFEGUARD_STOP,
    UrSafetyModeEnum.AUTOMATIC_MODE_SAFEGUARD_STOP,
    UrSafetyModeEnum.SYSTEM_THREE_POSITION_ENABLING_STOP,
    UrSafetyModeEnum.SYSTEM_EMERGENCY_STOP,
    UrSafetyModeEnum.ROBOT_EMERGENCY_STOP,
})

ERROR_SAFETY_MODES = frozenset({
    UrSafetyModeEnum.VIOLATION,
    UrSafetyModeEnum.FAULT,
    UrSafetyModeEnum.RECOVERY,
    UrSafetyModeEnum.VALIDATE_JOINT_ID,
    UrSafetyModeEnum.UNDEFINED_SAFETY_MODE,
})

STOPPED_ROBOT_MODES = frozenset({
    UrRobotModeEnum.POWER_OFF,
    UrRobotModeEnum.IDLE,
    UrRobotModeEnum.POWER_ON,
    UrRobotModeEnum.BOOTING,
    UrRobotModeEnum.CONFIRM_SAFETY,
    UrRobotModeEnum.BACKDRIVE,
})

ERROR_ROBOT_MODES = frozenset({UrRobotModeEnum.NO_CONTROLLER, UrRobotModeEnum.UPDATING_FIRMWARE})


def map_ur_status(snapshot: UrStatusSnapshotDTO) -> RobotStatusDTO:
    """Return the robot state for ``snapshot``.

    Priority when several conditions apply: CONNECTION_LOSS > ERROR > STOPPED.
    The description lists every reason of the winning state.
    """
    connection_loss: list[str] = []
    error: list[str] = []
    stopped: list[str] = []

    if not snapshot.driver_alive:
        connection_loss.append('robot driver is not running')
    if snapshot.dashboard_ok is False:
        connection_loss.append('dashboard server not reachable')

    if snapshot.robot_mode is None:
        connection_loss.append('robot_mode not received')
    else:
        robot_mode = UrRobotModeEnum.from_value(snapshot.robot_mode)
        if robot_mode is None:
            error.append(f'robot_mode={snapshot.robot_mode} (unknown)')
        elif robot_mode == UrRobotModeEnum.DISCONNECTED:
            connection_loss.append(f'robot_mode={robot_mode.value}')
        elif robot_mode in ERROR_ROBOT_MODES:
            error.append(f'robot_mode={robot_mode.value}')
        elif robot_mode in STOPPED_ROBOT_MODES:
            stopped.append(f'robot_mode={robot_mode.value}')

    if snapshot.safety_mode is None:
        connection_loss.append('safety_mode not received')
    else:
        safety_mode = UrSafetyModeEnum.from_value(snapshot.safety_mode)
        if safety_mode is None:
            error.append(f'safety_mode={snapshot.safety_mode} (unknown)')
        elif safety_mode in ERROR_SAFETY_MODES:
            error.append(f'safety_mode={safety_mode.value}')
        elif safety_mode in STOPPED_SAFETY_MODES:
            stopped.append(f'safety_mode={safety_mode.value}')

    if snapshot.program_running is None:
        connection_loss.append('robot_program_running not received')
    elif not snapshot.program_running:
        stopped.append('external control program not running')

    if snapshot.dashboard_ok is None:
        connection_loss.append('dashboard server not probed')

    for state, reasons in (
        (RobotStateEnum.CONNECTION_LOSS, connection_loss),
        (RobotStateEnum.ERROR, error),
        (RobotStateEnum.STOPPED, stopped),
    ):
        if reasons:
            return RobotStatusDTO(state=state, description=', '.join(reasons))
    return RobotStatusDTO(state=RobotStateEnum.OPERATIONAL)


def program_restart_allowed(snapshot: UrStatusSnapshotDTO) -> bool:
    """True if only the external control program keeps the robot from being operational.

    The program may be (re)started automatically only when the robot is powered on with
    released brakes (RUNNING) and the safety system is in a normal state.
    """
    if not snapshot.driver_alive or snapshot.dashboard_ok is not True or snapshot.program_running is not False:
        return False
    if snapshot.robot_mode is None or snapshot.safety_mode is None:
        return False
    return (
        UrRobotModeEnum.from_value(snapshot.robot_mode) == UrRobotModeEnum.RUNNING
        and UrSafetyModeEnum.from_value(snapshot.safety_mode) in OPERATIONAL_SAFETY_MODES
    )
