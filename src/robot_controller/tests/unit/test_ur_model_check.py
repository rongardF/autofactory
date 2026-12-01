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
"""Unit tests of the UR model verification rule."""

import pytest

from robot_controller.enums import RobotModelEnum
from robot_controller.utils.ur_model_check import ur_model_mismatch


@pytest.mark.parametrize('expected, reported, major', [
    (RobotModelEnum.UR10, 'UR10', 3),
    (RobotModelEnum.UR10E, 'UR10', 5),
    (RobotModelEnum.UR10E, 'UR10e', 5),
    (RobotModelEnum.UR20, 'UR20', 5),
    (RobotModelEnum.UR12E, 'UR12e', 10),
])
def test_matching_models(expected, reported, major):
    assert ur_model_mismatch(expected, reported, major) == ''


@pytest.mark.parametrize('expected, reported, major', [
    (RobotModelEnum.UR10, 'UR10', 5),
    (RobotModelEnum.UR10E, 'UR10', 3),
    (RobotModelEnum.UR10E, 'UR5', 5),
    (RobotModelEnum.UR20, 'UR30', 5),
])
def test_mismatching_models(expected, reported, major):
    assert expected.value in ur_model_mismatch(expected, reported, major)
