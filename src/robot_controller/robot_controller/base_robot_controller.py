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
"""Lifecycle skeleton shared by every robot controller node.

A robot controller starts and supervises the software that talks to one robot,
reports the robot state on ``~/robot_state`` while it is active and configures
the payload through ``~/set_payload``. It never changes its own lifecycle state:
the node that manages it (the movement controller) deactivates it when the
reported state is not ``OPERATIONAL`` and re-activates it to recover.
"""

from __future__ import annotations

from abc import abstractmethod
from collections.abc import Callable
from threading import Lock
from typing import Any

import rclpy
from pydantic import ValidationError
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.lifecycle import LifecycleState, TransitionCallbackReturn
from rclpy.publisher import Publisher
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.service import Service
from rclpy.time import Time
from station_utils.autofactory_base_node import AutofactoryBaseNode
from tf2_ros import Buffer, TransformListener

from robot_controller.exceptions import RobotControllerError
from robot_controller.models.payload_dto import PayloadDTO
from robot_controller.models.robot_controller_config_dto import BaseRobotControllerConfigDTO
from robot_controller.models.robot_status_dto import RobotStatusDTO
from robot_controller.msg import RobotState
from robot_controller.srv import SetPayload
from robot_controller.utils.payload_transform import transform_payload


class BaseRobotController(AutofactoryBaseNode):
    """Common lifecycle handling; vendor nodes implement the ``_vendor_*`` hooks."""

    ROBOT_STATE_TOPIC = '~/robot_state'
    ROBOT_STATE_QOS = QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
    )
    SET_PAYLOAD_SERVICE = '~/set_payload'

    def __init__(self, node_name: str, **kwargs: Any) -> None:
        """Declare the common and the vendor-specific parameters.

        :param node_name: ROS 2 node name.
        :param kwargs: Forwarded to :class:`AutofactoryBaseNode`.
        """
        super().__init__(node_name, **kwargs)
        self._config: BaseRobotControllerConfigDTO | None = None
        self._status_lock = Lock()
        self._active = False
        self._last_status: RobotStatusDTO | None = None
        self._state_publisher: Publisher | None = None
        self._payload_service: Service | None = None
        self._tf_buffer: Buffer | None = None
        self._tf_listener: TransformListener | None = None
        self._service_group = ReentrantCallbackGroup()

        defaults = BaseRobotControllerConfigDTO()
        self._declare('flange_frame', defaults.flange_frame, 'Frame the robot expects the payload in')
        self._declare('tf_timeout_s', defaults.tf_timeout_s, 'Timeout of the payload frame TF lookup in s')
        self._declare('service_timeout_s', defaults.service_timeout_s,
                      'Timeout of a single service call to the robot driver in s')
        self._declare_vendor_parameters()

    # region vendor hooks
    @abstractmethod
    def _declare_vendor_parameters(self) -> None:
        """Declare the vendor-specific parameters."""

    @abstractmethod
    def _build_config(self) -> BaseRobotControllerConfigDTO:
        """Build the frozen configuration from the parameters.

        :raises ValidationError: If a parameter value is invalid.
        """

    def _vendor_configure(self) -> None:
        """Create the vendor-specific internal services without starting them.

        :raises RobotControllerError: If they cannot be created.
        """

    @abstractmethod
    def _vendor_activate(self) -> RobotStatusDTO:
        """Bring the robot (or its simulation) into a usable state and return its state.

        Everything started here must be stopped by :meth:`_vendor_deactivate`, which is
        also called when the activation fails.

        :raises RobotControllerError: If the robot cannot be brought up.
        """

    def _vendor_start_monitoring(self) -> None:
        """Start reporting state changes through :meth:`_report_status` (called once active)."""

    @abstractmethod
    def _vendor_deactivate(self) -> None:
        """Stop monitoring and everything started by :meth:`_vendor_activate`; must not raise."""

    def _vendor_cleanup(self) -> None:
        """Release the internal services created by :meth:`_vendor_configure`; must not raise."""

    @abstractmethod
    def _apply_payload(self, payload: PayloadDTO) -> None:
        """Configure ``payload`` (expressed in the flange frame) on the robot.

        :raises RobotControllerError: If the robot did not accept the payload.
        """
    # endregion vendor hooks

    # region lifecycle
    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Build the frozen configuration and the internal services."""
        try:
            self._config = self._build_config()
        except ValidationError as error:
            return self._fail(f'Invalid parameters: {error}')
        try:
            self._vendor_configure()
        except Exception as error:  # noqa: BLE001 - reported as a transition error
            self._config = None
            return self._fail(f'Configuration failed: {error}')
        self.get_logger().info('Configured')
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Bring the robot up and create the interfaces; fail unless the robot is operational."""
        try:
            status = self._vendor_activate()
        except Exception as error:  # noqa: BLE001 - reported as a transition error
            self._vendor_deactivate()
            return self._fail(f'Activation failed: {error}')
        if not status.is_operational:
            self._vendor_deactivate()
            return self._fail(f'Robot not operational: {status.summary()}')
        try:
            self._create_interfaces()
        except Exception as error:  # noqa: BLE001 - reported as a transition error
            self._destroy_interfaces()
            self._vendor_deactivate()
            return self._fail(f'Failed to create interfaces: {error}')
        with self._status_lock:
            self._active = True
            self._last_status = None
        self._report_status(status)
        self._vendor_start_monitoring()
        self.get_logger().info('Activated, robot is operational')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Remove the interfaces (``~/robot_state`` disappears) and stop the vendor services."""
        self._deactivate()
        self.get_logger().info('Deactivated')
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Drop the configuration and the internal services."""
        self._cleanup()
        self.get_logger().info('Cleaned up')
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Run whatever of deactivation and cleanup is still pending."""
        self._deactivate()
        self._cleanup()
        return TransitionCallbackReturn.SUCCESS

    def on_error(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Release everything and go back to unconfigured."""
        self._deactivate()
        self._cleanup()
        return TransitionCallbackReturn.SUCCESS
    # endregion lifecycle

    # region helpers for vendor nodes
    @property
    def config(self) -> BaseRobotControllerConfigDTO:
        """Configuration built in ``on_configure``.

        :raises RobotControllerError: If the node is not configured.
        """
        if self._config is None:
            raise RobotControllerError('node is not configured')
        return self._config

    def _declare(self, name: str, default: Any, description: str) -> None:
        self.declare_parameter(name, default, ParameterDescriptor(description=description))

    def _param(self, name: str) -> Any:
        return self.get_parameter(name).value

    def _report_status(self, status: RobotStatusDTO) -> None:
        """Publish ``status`` on ``~/robot_state`` if the node is active and the status changed (thread-safe)."""
        with self._status_lock:
            if not self._active or self._state_publisher is None or status == self._last_status:
                return
            self._last_status = status
            self._state_publisher.publish(status.to_msg(self.get_clock().now().to_msg()))
        if status.is_operational:
            self.get_logger().info('Robot state: OPERATIONAL')
        else:
            self.get_logger().warning(f'Robot state: {status.summary()}')

    @property
    def last_status(self) -> RobotStatusDTO | None:
        """Last published robot status; None while inactive."""
        with self._status_lock:
            return self._last_status if self._active else None
    # endregion helpers for vendor nodes

    # region internals
    def _fail(self, reason: str) -> TransitionCallbackReturn:
        self.get_logger().error(reason)
        self._publish_transition_error(reason)
        return TransitionCallbackReturn.FAILURE

    def _create_interfaces(self) -> None:
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._state_publisher = self.create_publisher(RobotState, self.ROBOT_STATE_TOPIC, self.ROBOT_STATE_QOS)
        self._payload_service = self.create_service(
            SetPayload, self.SET_PAYLOAD_SERVICE, self._on_set_payload, callback_group=self._service_group
        )

    def _destroy_interfaces(self) -> None:
        with self._status_lock:
            self._active = False
            self._last_status = None
            publisher, self._state_publisher = self._state_publisher, None
        if publisher is not None:
            self.destroy_publisher(publisher)
        if self._payload_service is not None:
            self.destroy_service(self._payload_service)
            self._payload_service = None
        if self._tf_listener is not None:
            self._tf_listener.unregister()
            self._tf_listener = None
        self._tf_buffer = None

    def _deactivate(self) -> None:
        was_active = self._active or self._state_publisher is not None
        self._destroy_interfaces()
        if was_active:
            self._vendor_deactivate()

    def _cleanup(self) -> None:
        if self._config is not None:
            self._vendor_cleanup()
        self._config = None

    def _on_set_payload(self, request: SetPayload.Request, response: SetPayload.Response) -> SetPayload.Response:
        try:
            transition = request.transition_time
            payload = PayloadDTO.from_msg(request.payload, transition.sec + transition.nanosec * 1e-9)
            self._apply_payload(self._to_flange_frame(payload))
        except (ValidationError, RobotControllerError) as error:
            response.success = False
            response.error_message = f'Set payload failed: {error}'
            self.get_logger().error(response.error_message)
            return response
        except Exception as error:  # noqa: BLE001 - never let an exception leave the service
            response.success = False
            response.error_message = f'Set payload failed unexpectedly: {error!r}'
            self.get_logger().error(response.error_message)
            return response
        response.success = True
        response.error_message = ''
        self.get_logger().info(f'Payload set: {payload.mass} kg in {payload.frame_id or self.config.flange_frame}')
        return response

    def _to_flange_frame(self, payload: PayloadDTO) -> PayloadDTO:
        flange = self.config.flange_frame
        if payload.frame_id in ('', flange):
            return payload.model_copy(update={'frame_id': flange})
        buffer = self._tf_buffer
        if buffer is None:
            raise RobotControllerError('node is not active')
        try:
            transform = buffer.lookup_transform(
                flange, payload.frame_id, Time(), timeout=Duration(seconds=self.config.tf_timeout_s)
            ).transform
        except Exception as error:  # noqa: BLE001 - every TF failure means the frame cannot be used
            raise RobotControllerError(
                f"cannot transform '{payload.frame_id}' to '{flange}': {error}"
            ) from error
        t, q = transform.translation, transform.rotation
        return transform_payload(payload, flange, (t.x, t.y, t.z), (q.x, q.y, q.z, q.w))
    # endregion internals


def run_node(factory: Callable[[], BaseRobotController], args: list[str] | None = None) -> None:
    """Create a robot controller node and spin it on a multi-threaded executor until shutdown."""
    rclpy.init(args=args)
    node = factory()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
