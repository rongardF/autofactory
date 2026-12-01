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
"""Payload attached to the robot flange."""

from __future__ import annotations

import math

from geometry_msgs.msg import InertiaStamped
from pydantic import BaseModel, ConfigDict, Field, field_validator

Vector3 = tuple[float, float, float]
InertiaTensor = tuple[float, float, float, float, float, float]


class PayloadDTO(BaseModel):
    """Mass, center of mass and inertia of a payload, expressed in ``frame_id``."""

    model_config = ConfigDict(frozen=True)

    frame_id: str = Field(
        default='', description='Frame the center of mass and the inertia axes are expressed in; empty = flange frame'
    )
    mass: float = Field(ge=0.0, description='Payload mass in kg')
    center_of_mass: Vector3 = Field(default=(0.0, 0.0, 0.0), description='Center of mass in m, in frame_id')
    inertia: InertiaTensor = Field(
        default=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        description='Inertia tensor about the center of mass in kg*m^2 as (ixx, iyy, izz, ixy, ixz, iyz), '
        'axes aligned with frame_id',
    )
    transition_time_s: float = Field(
        default=0.0, ge=0.0, description='Time in s over which the robot ramps to the new payload; 0 = immediately'
    )

    @field_validator('mass', 'transition_time_s')
    @classmethod
    def _finite_scalar(cls, value: float) -> float:
        if not math.isfinite(value):
            raise ValueError('must be finite')
        return value

    @field_validator('center_of_mass', 'inertia')
    @classmethod
    def _finite_vector(cls, value: tuple[float, ...]) -> tuple[float, ...]:
        if not all(math.isfinite(v) for v in value):
            raise ValueError('all values must be finite')
        return value

    @field_validator('inertia')
    @classmethod
    def _non_negative_principal_moments(cls, value: InertiaTensor) -> InertiaTensor:
        if any(v < 0.0 for v in value[:3]):
            raise ValueError('ixx, iyy and izz must not be negative')
        return value

    @classmethod
    def from_msg(cls, payload: InertiaStamped, transition_time_s: float = 0.0) -> PayloadDTO:
        """Payload of an ``InertiaStamped`` message.

        :raises ValidationError: If a value is invalid (e.g. negative mass).
        """
        inertia = payload.inertia
        return cls(
            frame_id=payload.header.frame_id,
            mass=inertia.m,
            center_of_mass=(inertia.com.x, inertia.com.y, inertia.com.z),
            inertia=(inertia.ixx, inertia.iyy, inertia.izz, inertia.ixy, inertia.ixz, inertia.iyz),
            transition_time_s=transition_time_s,
        )
