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
"""Unit tests of the UR status to robot state mapping."""

import pytest

from robot_controller.enums import RobotStateEnum, UrRobotModeEnum, UrSafetyModeEnum
from robot_controller.models import UrStatusSnapshotDTO
from robot_controller.utils.ur_state_mapping import map_ur_status, program_restart_allowed

RUNNING = 7
NORMAL = 1


def _snapshot(**overrides) -> UrStatusSnapshotDTO:
    values = {'robot_mode': RUNNING, 'safety_mode': NORMAL, 'program_running': True, 'dashboard_ok': True}
    values.update(overrides)
    return UrStatusSnapshotDTO(**values)


def _value(enum_member, enum_type) -> int:
    return next(v for v in range(-1, 20) if enum_type.from_value(v) == enum_member)


@pytest.mark.parametrize('safety_mode', [UrSafetyModeEnum.NORMAL, UrSafetyModeEnum.REDUCED])
def test_operational(safety_mode):
    status = map_ur_status(_snapshot(safety_mode=_value(safety_mode, UrSafetyModeEnum)))
    assert status.state == RobotStateEnum.OPERATIONAL
    assert status.description == ''


@pytest.mark.parametrize('snapshot, reason', [
    (_snapshot(dashboard_ok=False), 'dashboard server not reachable'),
    (_snapshot(driver_alive=False), 'robot driver is not running'),
    (_snapshot(robot_mode=0), 'robot_mode=DISCONNECTED'),
    (_snapshot(robot_mode=None), 'robot_mode not received'),
    (_snapshot(dashboard_ok=None), 'dashboard server not probed'),
])
def test_connection_loss(snapshot, reason):
    status = map_ur_status(snapshot)
    assert status.state == RobotStateEnum.CONNECTION_LOSS
    assert reason in status.description


@pytest.mark.parametrize('safety_mode', [
    UrSafetyModeEnum.PROTECTIVE_STOP, UrSafetyModeEnum.SAFEGUARD_STOP,
    UrSafetyModeEnum.AUTOMATIC_MODE_SAFEGUARD_STOP, UrSafetyModeEnum.SYSTEM_THREE_POSITION_ENABLING_STOP,
    UrSafetyModeEnum.SYSTEM_EMERGENCY_STOP, UrSafetyModeEnum.ROBOT_EMERGENCY_STOP,
])
def test_stopped_by_safety_mode(safety_mode):
    status = map_ur_status(_snapshot(safety_mode=_value(safety_mode, UrSafetyModeEnum)))
    assert status.state == RobotStateEnum.STOPPED
    assert status.description == f'safety_mode={safety_mode.value}'


@pytest.mark.parametrize('robot_mode', [
    UrRobotModeEnum.POWER_OFF, UrRobotModeEnum.IDLE, UrRobotModeEnum.POWER_ON,
    UrRobotModeEnum.BOOTING, UrRobotModeEnum.CONFIRM_SAFETY, UrRobotModeEnum.BACKDRIVE,
])
def test_stopped_by_robot_mode(robot_mode):
    status = map_ur_status(_snapshot(robot_mode=_value(robot_mode, UrRobotModeEnum)))
    assert status.state == RobotStateEnum.STOPPED


def test_stopped_by_program_not_running():
    status = map_ur_status(_snapshot(program_running=False))
    assert status.state == RobotStateEnum.STOPPED
    assert 'program not running' in status.description


@pytest.mark.parametrize('safety_mode', [
    UrSafetyModeEnum.VIOLATION, UrSafetyModeEnum.FAULT, UrSafetyModeEnum.RECOVERY,
    UrSafetyModeEnum.VALIDATE_JOINT_ID, UrSafetyModeEnum.UNDEFINED_SAFETY_MODE,
])
def test_error_by_safety_mode(safety_mode):
    status = map_ur_status(_snapshot(safety_mode=_value(safety_mode, UrSafetyModeEnum)))
    assert status.state == RobotStateEnum.ERROR


@pytest.mark.parametrize('overrides', [
    {'robot_mode': -1}, {'robot_mode': 8}, {'robot_mode': 42}, {'safety_mode': 99},
])
def test_error_by_robot_mode_or_unknown_value(overrides):
    assert map_ur_status(_snapshot(**overrides)).state == RobotStateEnum.ERROR


def test_priority_connection_loss_over_error_over_stopped():
    fault, protective_stop, power_off = 9, 3, 3
    assert map_ur_status(_snapshot(safety_mode=fault, dashboard_ok=False)).state == RobotStateEnum.CONNECTION_LOSS
    assert map_ur_status(_snapshot(safety_mode=fault, robot_mode=power_off)).state == RobotStateEnum.ERROR
    status = map_ur_status(_snapshot(safety_mode=protective_stop, program_running=False))
    assert status.state == RobotStateEnum.STOPPED
    assert status.description == 'safety_mode=PROTECTIVE_STOP, external control program not running'


def test_program_restart_only_when_running_and_safe():
    assert program_restart_allowed(_snapshot(program_running=False))
    assert program_restart_allowed(_snapshot(program_running=False, safety_mode=2))
    assert not program_restart_allowed(_snapshot(program_running=False, safety_mode=3))
    assert not program_restart_allowed(_snapshot(program_running=False, robot_mode=5))
    assert not program_restart_allowed(_snapshot(program_running=False, dashboard_ok=False))
    assert not program_restart_allowed(_snapshot(program_running=True))
