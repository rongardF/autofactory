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
"""Unit tests of the conversions between robot states and ``RobotState`` messages."""

import pytest
from builtin_interfaces.msg import Time

from robot_controller.enums import RobotStateEnum
from robot_controller.models import RobotStatusDTO
from robot_controller.msg import RobotState


@pytest.mark.parametrize('state', list(RobotStateEnum))
def test_status_round_trip(state):
    status = RobotStatusDTO(state=state, description='' if state == RobotStateEnum.OPERATIONAL else 'reason')
    msg = status.to_msg(Time(sec=3))
    assert msg.stamp.sec == 3
    assert RobotStatusDTO.from_msg(msg) == status


def test_unknown_state_value_maps_to_error():
    status = RobotStatusDTO.from_msg(RobotState(state=42))
    assert status.state == RobotStateEnum.ERROR
    assert '42' in status.description
    assert RobotStateEnum.from_msg_value(42) is None
