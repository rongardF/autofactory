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
"""Robot mode reported by a Universal Robots controller (``ur_dashboard_msgs/msg/RobotMode``)."""

from __future__ import annotations

from enum import Enum


class UrRobotModeEnum(str, Enum):
    """Named UR robot modes; :meth:`from_value` converts the numeric message value."""

    NO_CONTROLLER = 'NO_CONTROLLER'
    DISCONNECTED = 'DISCONNECTED'
    CONFIRM_SAFETY = 'CONFIRM_SAFETY'
    BOOTING = 'BOOTING'
    POWER_OFF = 'POWER_OFF'
    POWER_ON = 'POWER_ON'
    IDLE = 'IDLE'
    BACKDRIVE = 'BACKDRIVE'
    RUNNING = 'RUNNING'
    UPDATING_FIRMWARE = 'UPDATING_FIRMWARE'

    @classmethod
    def from_value(cls, value: int) -> UrRobotModeEnum | None:
        """Return the mode of a ``RobotMode.mode`` value; None if the value is unknown."""
        return _BY_VALUE.get(value)


_BY_VALUE: dict[int, UrRobotModeEnum] = {
    -1: UrRobotModeEnum.NO_CONTROLLER,
    0: UrRobotModeEnum.DISCONNECTED,
    1: UrRobotModeEnum.CONFIRM_SAFETY,
    2: UrRobotModeEnum.BOOTING,
    3: UrRobotModeEnum.POWER_OFF,
    4: UrRobotModeEnum.POWER_ON,
    5: UrRobotModeEnum.IDLE,
    6: UrRobotModeEnum.BACKDRIVE,
    7: UrRobotModeEnum.RUNNING,
    8: UrRobotModeEnum.UPDATING_FIRMWARE,
}
