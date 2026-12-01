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
"""Unit tests of the payload model and its frame transformation."""

import math

import numpy as np
import pytest
from pydantic import ValidationError

from robot_controller.models import PayloadDTO
from robot_controller.utils.payload_transform import transform_payload

IDENTITY = (0.0, 0.0, 0.0, 1.0)
ROT_Z_90 = (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))


def _payload(**overrides) -> PayloadDTO:
    values = {'frame_id': 'tool_tcp', 'mass': 2.0, 'center_of_mass': (0.1, 0.0, 0.05),
              'inertia': (0.01, 0.02, 0.03, 0.0, 0.0, 0.0)}
    values.update(overrides)
    return PayloadDTO(**values)


@pytest.mark.parametrize('overrides', [
    {'mass': -1.0}, {'mass': math.nan}, {'transition_time_s': -0.1},
    {'center_of_mass': (math.inf, 0.0, 0.0)}, {'inertia': (-0.1, 0.0, 0.0, 0.0, 0.0, 0.0)},
])
def test_invalid_payload_is_rejected(overrides):
    with pytest.raises(ValidationError):
        _payload(**overrides)


def test_identity_keeps_values_and_sets_target_frame():
    result = transform_payload(_payload(), 'tool0', (0.0, 0.0, 0.0), IDENTITY)
    assert result.frame_id == 'tool0'
    assert result.center_of_mass == pytest.approx((0.1, 0.0, 0.05))
    assert result.inertia == pytest.approx((0.01, 0.02, 0.03, 0.0, 0.0, 0.0))
    assert result.mass == 2.0


def test_translation_moves_center_of_mass_only():
    result = transform_payload(_payload(), 'tool0', (0.0, 0.0, 0.2), IDENTITY)
    assert result.center_of_mass == pytest.approx((0.1, 0.0, 0.25))
    assert result.inertia == pytest.approx((0.01, 0.02, 0.03, 0.0, 0.0, 0.0))


def test_rotation_rotates_center_of_mass_and_swaps_principal_moments():
    result = transform_payload(_payload(), 'tool0', (0.0, 0.0, 0.0), ROT_Z_90)
    assert result.center_of_mass == pytest.approx((0.0, 0.1, 0.05), abs=1e-12)
    assert result.inertia == pytest.approx((0.02, 0.01, 0.03, 0.0, 0.0, 0.0), abs=1e-12)


def test_rotation_of_full_tensor_matches_matrix_product():
    payload = _payload(inertia=(0.04, 0.05, 0.06, 0.001, 0.002, 0.003))
    angle = 0.7
    quaternion = (math.sin(angle / 2) / math.sqrt(3),) * 3 + (math.cos(angle / 2),)
    result = transform_payload(payload, 'tool0', (0.0, 0.0, 0.0), quaternion)
    ixx, iyy, izz, ixy, ixz, iyz = result.inertia
    tensor = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
    assert np.trace(tensor) == pytest.approx(0.15)
    assert np.linalg.eigvalsh(tensor) == pytest.approx(
        np.linalg.eigvalsh(np.array([[0.04, 0.001, 0.002], [0.001, 0.05, 0.003], [0.002, 0.003, 0.06]])))
