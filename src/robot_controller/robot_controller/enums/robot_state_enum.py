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
"""Vendor-neutral state of a robot."""

from __future__ import annotations

from enum import Enum

from robot_controller.msg import RobotState


class RobotStateEnum(str, Enum):
    """State of a robot as reported on ``~/robot_state`` (see ``robot_controller/msg/RobotState``)."""

    OPERATIONAL = 'OPERATIONAL'
    CONNECTION_LOSS = 'CONNECTION_LOSS'
    STOPPED = 'STOPPED'
    ERROR = 'ERROR'

    @classmethod
    def from_msg_value(cls, value: int) -> RobotStateEnum | None:
        """State of a ``RobotState.state`` value; None if the value is not a known constant."""
        return next((state for state, msg_value in _MSG_VALUES.items() if msg_value == value), None)

    def to_msg_value(self) -> int:
        """``RobotState.state`` constant of this state."""
        return _MSG_VALUES[self]


_MSG_VALUES: dict[RobotStateEnum, int] = {
    RobotStateEnum.OPERATIONAL: RobotState.OPERATIONAL,
    RobotStateEnum.CONNECTION_LOSS: RobotState.CONNECTION_LOSS,
    RobotStateEnum.STOPPED: RobotState.STOPPED,
    RobotStateEnum.ERROR: RobotState.ERROR,
}
