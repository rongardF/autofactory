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
"""Express a payload in another frame that is rigidly attached to it."""

from __future__ import annotations

import numpy as np

from robot_controller.models.payload_dto import PayloadDTO

Quaternion = tuple[float, float, float, float]
Translation = tuple[float, float, float]


def rotation_matrix(quaternion: Quaternion) -> np.ndarray:
    """3x3 rotation matrix of a quaternion given as (x, y, z, w); the quaternion is normalised."""
    x, y, z, w = quaternion
    norm = float(np.sqrt(x * x + y * y + z * z + w * w))
    if norm == 0.0:
        raise ValueError('quaternion has zero length')
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ])


def transform_payload(
    payload: PayloadDTO, target_frame: str, translation: Translation, rotation: Quaternion
) -> PayloadDTO:
    """Return ``payload`` expressed in ``target_frame``.

    ``translation`` and ``rotation`` map points from the payload frame to ``target_frame``
    (``p_target = R * p_payload + t``), i.e. the transform returned by a TF lookup with
    ``target_frame`` as target and ``payload.frame_id`` as source. The center of mass is
    transformed as a point; the inertia tensor is about the center of mass, so only its axes
    are rotated (``I_target = R * I * R^T``).
    """
    r = rotation_matrix(rotation)
    com = r @ np.asarray(payload.center_of_mass, dtype=float) + np.asarray(translation, dtype=float)
    ixx, iyy, izz, ixy, ixz, iyz = payload.inertia
    tensor = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]], dtype=float)
    rotated = r @ tensor @ r.T
    return payload.model_copy(update={
        'frame_id': target_frame,
        'center_of_mass': (float(com[0]), float(com[1]), float(com[2])),
        'inertia': (
            float(rotated[0, 0]), float(rotated[1, 1]), float(rotated[2, 2]),
            float(rotated[0, 1]), float(rotated[0, 2]), float(rotated[1, 2]),
        ),
    })
