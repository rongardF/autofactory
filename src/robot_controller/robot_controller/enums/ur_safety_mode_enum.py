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
"""Safety mode reported by a Universal Robots controller (``ur_dashboard_msgs/msg/SafetyMode``)."""

from __future__ import annotations

from enum import Enum


class UrSafetyModeEnum(str, Enum):
    """Named UR safety modes; :meth:`from_value` converts the numeric message value."""

    NORMAL = 'NORMAL'
    REDUCED = 'REDUCED'
    PROTECTIVE_STOP = 'PROTECTIVE_STOP'
    RECOVERY = 'RECOVERY'
    SAFEGUARD_STOP = 'SAFEGUARD_STOP'
    SYSTEM_EMERGENCY_STOP = 'SYSTEM_EMERGENCY_STOP'
    ROBOT_EMERGENCY_STOP = 'ROBOT_EMERGENCY_STOP'
    VIOLATION = 'VIOLATION'
    FAULT = 'FAULT'
    VALIDATE_JOINT_ID = 'VALIDATE_JOINT_ID'
    UNDEFINED_SAFETY_MODE = 'UNDEFINED_SAFETY_MODE'
    AUTOMATIC_MODE_SAFEGUARD_STOP = 'AUTOMATIC_MODE_SAFEGUARD_STOP'
    SYSTEM_THREE_POSITION_ENABLING_STOP = 'SYSTEM_THREE_POSITION_ENABLING_STOP'

    @classmethod
    def from_value(cls, value: int) -> UrSafetyModeEnum | None:
        """Return the mode of a ``SafetyMode.mode`` value; None if the value is unknown."""
        return _BY_VALUE.get(value)


_BY_VALUE: dict[int, UrSafetyModeEnum] = {
    1: UrSafetyModeEnum.NORMAL,
    2: UrSafetyModeEnum.REDUCED,
    3: UrSafetyModeEnum.PROTECTIVE_STOP,
    4: UrSafetyModeEnum.RECOVERY,
    5: UrSafetyModeEnum.SAFEGUARD_STOP,
    6: UrSafetyModeEnum.SYSTEM_EMERGENCY_STOP,
    7: UrSafetyModeEnum.ROBOT_EMERGENCY_STOP,
    8: UrSafetyModeEnum.VIOLATION,
    9: UrSafetyModeEnum.FAULT,
    10: UrSafetyModeEnum.VALIDATE_JOINT_ID,
    11: UrSafetyModeEnum.UNDEFINED_SAFETY_MODE,
    12: UrSafetyModeEnum.AUTOMATIC_MODE_SAFEGUARD_STOP,
    13: UrSafetyModeEnum.SYSTEM_THREE_POSITION_ENABLING_STOP,
}
