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
"""Latest status values received from a Universal Robots driver."""

from __future__ import annotations

from pydantic import BaseModel, ConfigDict, Field


class UrStatusSnapshotDTO(BaseModel):
    """Status inputs of the UR state mapping; ``None`` means 'not received yet'."""

    model_config = ConfigDict(frozen=True)

    robot_mode: int | None = Field(default=None, description='Last ur_dashboard_msgs/RobotMode.mode value')
    safety_mode: int | None = Field(default=None, description='Last ur_dashboard_msgs/SafetyMode.mode value')
    program_running: bool | None = Field(
        default=None, description='Last io_and_status_controller/robot_program_running value'
    )
    dashboard_ok: bool | None = Field(default=None, description='Result of the last dashboard connection probe')
    driver_alive: bool = Field(default=True, description='False once the driver launch process has exited')

    @property
    def is_complete(self) -> bool:
        """True once every status value has been received."""
        return None not in (self.robot_mode, self.safety_mode, self.program_running, self.dashboard_ok)
