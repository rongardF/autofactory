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
"""Validated configuration of the station manager."""

from __future__ import annotations

from collections.abc import Sequence

from lifecycle_msgs.msg import State
from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator

from station_utils.enums import LifecycleStateEnum

_STATE_BY_ID: dict[int, LifecycleStateEnum] = {
    State.PRIMARY_STATE_INACTIVE: LifecycleStateEnum.INACTIVE,
    State.PRIMARY_STATE_ACTIVE: LifecycleStateEnum.ACTIVE,
}


class ManagedNodeDTO(BaseModel):
    """A lifecycle node managed by the station manager."""

    model_config = ConfigDict(frozen=True)

    name: str = Field(
        pattern=r'^(/[A-Za-z0-9_]+)+$',
        description='Fully-qualified name of the lifecycle node, e.g. /ns/node.',
    )
    expected_state: LifecycleStateEnum = Field(
        description='Primary lifecycle state the node must be in once the station manager is active.',
    )

    @field_validator('expected_state')
    @classmethod
    def _check_expected_state(cls, value: LifecycleStateEnum) -> LifecycleStateEnum:
        if value not in _STATE_BY_ID.values():
            raise ValueError(f"must be 'inactive' or 'active', got '{value.value}'")
        return value


class StationManagerConfigDTO(BaseModel):
    """Managed nodes in the order they are configured and activated."""

    model_config = ConfigDict(frozen=True)

    nodes: tuple[ManagedNodeDTO, ...] = Field(
        default=(),
        description='Managed nodes in dependency order; dependencies come first.',
    )

    @model_validator(mode='after')
    def _check_unique_names(self) -> StationManagerConfigDTO:
        names = [node.name for node in self.nodes]
        duplicates = sorted({name for name in names if names.count(name) > 1})
        if duplicates:
            raise ValueError(f'duplicate node names: {", ".join(duplicates)}')
        return self

    @classmethod
    def from_parameters(cls, names: Sequence[str], expected_states: Sequence[int]) -> StationManagerConfigDTO:
        """Build the configuration from the ``nodes.names`` and ``nodes.expected_state`` parameters.

        :raises ValueError: If the lists differ in length or an expected state id is not
            ``lifecycle_msgs/State`` ``inactive`` (2) or ``active`` (3).
        :raises pydantic.ValidationError: If a node name is malformed or duplicated.
        """
        if len(names) != len(expected_states):
            raise ValueError(
                f"'nodes.names' has {len(names)} entries but 'nodes.expected_state' has {len(expected_states)}"
            )
        unknown = [state_id for state_id in expected_states if state_id not in _STATE_BY_ID]
        if unknown:
            raise ValueError(
                f"'nodes.expected_state' accepts only {State.PRIMARY_STATE_INACTIVE} (inactive) "
                f'and {State.PRIMARY_STATE_ACTIVE} (active), got {unknown}'
            )
        return cls(
            nodes=tuple(
                ManagedNodeDTO(name=name, expected_state=_STATE_BY_ID[state_id])
                for name, state_id in zip(names, expected_states, strict=True)
            )
        )
