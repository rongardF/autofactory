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
"""Check that a connected Universal Robots arm is the expected model."""

from __future__ import annotations

from robot_controller.enums.robot_model_enum import RobotModelEnum

# CB3 robots run PolyScope 3.x and report the same base model name as their e-Series successors.
_CB3_MODELS = frozenset({RobotModelEnum.UR3, RobotModelEnum.UR5, RobotModelEnum.UR10})
_CB3_POLYSCOPE_MAJOR = 3


def ur_model_mismatch(expected: RobotModelEnum, reported_model: str, polyscope_major: int) -> str:
    """Return why the reported robot is not ``expected``; empty if it is.

    The dashboard server reports the base model (e.g. ``UR10`` for both a UR10 and a UR10e);
    the series follows from the PolyScope major version (3 = CB3, 5 = e-Series, 10 = PolyScope X).
    """
    reported = reported_model.strip().lower()
    expected_name = expected.value
    if expected in _CB3_MODELS:
        if reported == expected_name and polyscope_major == _CB3_POLYSCOPE_MAJOR:
            return ''
    elif reported == expected_name:
        return ''
    elif expected_name.endswith('e') and reported == expected_name[:-1] and polyscope_major > _CB3_POLYSCOPE_MAJOR:
        return ''
    return (
        f"expected robot model '{expected_name}' but the robot reports '{reported_model.strip()}' "
        f'with PolyScope {polyscope_major}.x'
    )
