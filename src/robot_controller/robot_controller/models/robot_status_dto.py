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
"""Robot state together with its human-readable detail."""

from __future__ import annotations

from builtin_interfaces.msg import Time
from pydantic import BaseModel, ConfigDict, Field

from robot_controller.enums.robot_state_enum import RobotStateEnum
from robot_controller.msg import RobotState


class RobotStatusDTO(BaseModel):
    """State of the robot and why it is in that state."""

    model_config = ConfigDict(frozen=True)

    state: RobotStateEnum = Field(description='Vendor-neutral robot state')
    description: str = Field(default='', description='Human-readable detail; empty if OPERATIONAL')

    @property
    def is_operational(self) -> bool:
        """True if the robot accepts motion commands."""
        return self.state == RobotStateEnum.OPERATIONAL

    def summary(self) -> str:
        """``STATE`` or ``STATE (description)``."""
        return f'{self.state.value} ({self.description})' if self.description else self.state.value

    @classmethod
    def from_msg(cls, msg: RobotState) -> RobotStatusDTO:
        """Status of a ``RobotState`` message; an unknown state value maps to ERROR."""
        state = RobotStateEnum.from_msg_value(msg.state)
        if state is None:
            return cls(state=RobotStateEnum.ERROR, description=f'unknown robot state value {msg.state}')
        return cls(state=state, description=msg.description)

    def to_msg(self, stamp: Time) -> RobotState:
        """``RobotState`` message of this status, stamped with ``stamp``."""
        return RobotState(state=self.state.to_msg_value(), description=self.description, stamp=stamp)
