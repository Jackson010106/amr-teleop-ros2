# Copyright 2026 AMR Teleop Project Contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Main ROS 2 Jazzy node for AMR Bluetooth gamepad teleoperation."""

from dataclasses import replace
import signal
import time
from typing import Optional

from amr_teleop.controller_handler import (
    ControllerConfig,
    ControllerHandler,
    ControllerSample,
)
from amr_teleop.motor_interface import MotorInterface
from amr_teleop.safety_monitor import SafetyConfig, SafetyMonitor, SafetyState
from amr_teleop.velocity_mapper import (
    VelocityCommand,
    VelocityMapper,
    VelocityMapperConfig,
)
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy


class AmrTeleopNode(Node):
    """Subscribe to /joy, enforce safety interlocks, and publish velocities."""

    def __init__(self) -> None:
        """Declare parameters, construct modules, and start the control loop."""
        super().__init__('amr_teleop_node')
        self._declare_parameters()

        test_mode = bool(self.get_parameter('test_mode').value)
        command_topic = str(self.get_parameter('command_topic').value)
        test_command_topic = str(self.get_parameter('test_command_topic').value)
        command_msg_type = str(self.get_parameter('command_msg_type').value)
        command_frame_id = str(self.get_parameter('command_frame_id').value)
        joy_topic = str(self.get_parameter('joy_topic').value)
        publish_rate_hz = max(1.0, float(self.get_parameter('publish_rate_hz').value))
        self._immediate_zero_on_disable = bool(
            self.get_parameter('immediate_zero_on_disable').value
        )

        self._controller = ControllerHandler(
            ControllerConfig(
                forward_trigger_axis=int(
                    self.get_parameter('axes.forward_trigger').value
                ),
                reverse_trigger_axis=int(
                    self.get_parameter('axes.reverse_trigger').value
                ),
                steering_axis=int(self.get_parameter('axes.steering').value),
                trigger_rest_value=float(
                    self.get_parameter('axes.trigger_rest_value').value
                ),
                trigger_full_value=float(
                    self.get_parameter('axes.trigger_full_value').value
                ),
                steering_sign=float(self.get_parameter('axes.steering_sign').value),
                arm_toggle_button=int(self.get_parameter('buttons.arm_toggle').value),
                deadman_button=int(self.get_parameter('buttons.deadman').value),
                emergency_disable_button=int(
                    self.get_parameter('buttons.emergency_disable').value
                ),
                forward_trigger_button=int(
                    self.get_parameter('buttons.forward_trigger_btn').value
                ),
                reverse_trigger_button=int(
                    self.get_parameter('buttons.reverse_trigger_btn').value
                ),
            )
        )

        self._mapper = VelocityMapper(
            VelocityMapperConfig(
                max_forward_speed=float(
                    self.get_parameter('max_forward_speed').value
                ),
                max_reverse_speed=float(
                    self.get_parameter('max_reverse_speed').value
                ),
                max_angular_velocity=float(
                    self.get_parameter('max_angular_velocity').value
                ),
                trigger_deadzone=float(self.get_parameter('trigger_deadzone').value),
                joystick_deadzone=float(
                    self.get_parameter('joystick_deadzone').value
                ),
                steering_sensitivity=float(
                    self.get_parameter('steering_sensitivity').value
                ),
                steering_expo=float(self.get_parameter('steering_expo').value),
                input_filter_alpha=float(
                    self.get_parameter('input_filter_alpha').value
                ),
                linear_accel_limit=float(
                    self.get_parameter('linear_accel_limit').value
                ),
                linear_decel_limit=float(
                    self.get_parameter('linear_decel_limit').value
                ),
                angular_accel_limit=float(
                    self.get_parameter('angular_accel_limit').value
                ),
                angular_decel_limit=float(
                    self.get_parameter('angular_decel_limit').value
                ),
                reverse_enabled=bool(self.get_parameter('reverse_enabled').value),
                invert_steering_in_reverse=bool(
                    self.get_parameter('axes.invert_steering_in_reverse').value
                ),
                zero_angular_on_conflict=bool(
                    self.get_parameter('zero_angular_on_conflict').value
                ),
            )
        )

        self._safety = SafetyMonitor(
            SafetyConfig(
                software_enabled=bool(self.get_parameter('software_enabled').value),
                controller_timeout_sec=float(
                    self.get_parameter('controller_timeout_sec').value
                ),
                command_timeout_sec=float(
                    self.get_parameter('command_timeout_sec').value
                ),
                require_triggers_released_to_arm=bool(
                    self.get_parameter('require_triggers_released_to_arm').value
                ),
            )
        )

        self._motor = MotorInterface(
            node=self,
            command_topic=command_topic,
            test_command_topic=test_command_topic,
            test_mode=test_mode,
            command_msg_type=command_msg_type,
            command_frame_id=command_frame_id,
        )

        self._latest_sample: Optional[ControllerSample] = None
        self._last_joy_time: Optional[float] = None
        self._pending_arm_toggle = False
        self._last_tick_time = time.monotonic()
        self._last_state: Optional[SafetyState] = None
        self._last_reason = ''

        self._joy_sub = self.create_subscription(Joy, joy_topic, self._joy_callback, 10)
        self._timer = self.create_timer(1.0 / publish_rate_hz, self._control_tick)

        # Explicitly command zero velocity on startup.
        self._motor.publish_zero()

        mode_label = 'TEST_MODE (isolated)' if test_mode else 'HARDWARE_MODE'
        self.get_logger().info(
            f'amr_teleop_node started in {mode_label} | '
            f'joy_topic={joy_topic} | '
            f'output_topic={self._motor.active_topic} ({command_msg_type}) | '
            f'state={self._safety.state.value}'
        )
        if not test_mode and 'TBD' in self._motor.active_topic.upper():
            self.get_logger().warning(
                f"Output topic '{self._motor.active_topic}' still contains 'TBD'. "
                'Verify the motor interface in Phase 3 before hardware movement.'
            )

    def _declare_parameters(self) -> None:
        """Declare all configurable ROS 2 parameters with safe defaults."""
        defaults = {
            'test_mode': True,
            'command_topic': '/cmd_vel_stamped',
            'test_command_topic': '/teleop/cmd_vel_test',
            'command_msg_type': 'twist_stamped',
            'command_frame_id': 'base_footprint',
            'joy_topic': '/joy',
            'publish_rate_hz': 20.0,
            'axes.forward_trigger': 5,
            'axes.reverse_trigger': 2,
            'axes.steering': 0,
            'axes.trigger_rest_value': 1.0,
            'axes.trigger_full_value': -1.0,
            'axes.steering_sign': 1.0,
            'axes.invert_steering_in_reverse': False,
            'buttons.arm_toggle': 9,
            'buttons.deadman': 4,
            'buttons.emergency_disable': 1,
            'buttons.forward_trigger_btn': 7,
            'buttons.reverse_trigger_btn': 6,
            'max_forward_speed': 0.25,
            'max_reverse_speed': 0.15,
            'max_angular_velocity': 0.60,
            'trigger_deadzone': 0.05,
            'joystick_deadzone': 0.05,
            'steering_sensitivity': 1.0,
            'steering_expo': 1.0,
            'input_filter_alpha': 0.35,
            'linear_accel_limit': 0.40,
            'linear_decel_limit': 0.80,
            'angular_accel_limit': 1.00,
            'angular_decel_limit': 2.00,
            'software_enabled': True,
            'reverse_enabled': True,
            'controller_timeout_sec': 0.50,
            'command_timeout_sec': 0.50,
            'zero_angular_on_conflict': True,
            'immediate_zero_on_disable': True,
            'require_triggers_released_to_arm': True,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

    def _joy_callback(self, msg: Joy) -> None:
        """Parse incoming Joy messages and latch any arm-toggle rising edge."""
        sample = self._controller.parse(msg.axes, msg.buttons)
        self._latest_sample = sample
        self._last_joy_time = time.monotonic()
        if sample.valid and sample.arm_toggle_pressed:
            self._pending_arm_toggle = True

    def _control_tick(self) -> None:
        """Evaluate safety state and publish velocity or safe zero."""
        now = time.monotonic()
        dt = max(0.0, min(0.5, now - self._last_tick_time))
        self._last_tick_time = now

        sample = self._latest_sample
        if sample is not None and sample.valid:
            # Consume latched rising edge once per control tick.
            sample = replace(sample, arm_toggle_pressed=self._pending_arm_toggle)
        self._pending_arm_toggle = False

        status = self._safety.update(now, sample, self._last_joy_time)
        if status.entered_fault:
            self._controller.require_arm_release()

        if status.state != self._last_state or (
            status.reason == 'arm_rejected_triggers_active'
            and status.reason != self._last_reason
        ):
            msg = f'Safety state: {status.state.value} ({status.reason})'
            if (
                status.state == SafetyState.FAULT_STOP
                or status.reason == 'arm_rejected_triggers_active'
            ):
                self.get_logger().warning(msg)
            else:
                self.get_logger().info(msg)
            self._last_state = status.state
            self._last_reason = status.reason

        if status.allow_motion and sample is not None:
            cmd = self._mapper.update(sample, dt)
        elif self._immediate_zero_on_disable or status.state == SafetyState.FAULT_STOP:
            self._mapper.reset()
            cmd = VelocityCommand(0.0, 0.0)
        else:
            zero_sample = ControllerSample(valid=True, reason='disabled_ramp_down')
            cmd = self._mapper.update(zero_sample, dt)

        self._motor.publish(cmd)

    def safe_shutdown(self) -> None:
        """Disarm and publish repeated zero-velocity commands on shutdown."""
        self._safety.force_disarm('node_shutdown')
        self._mapper.reset()
        for _ in range(3):
            try:
                self._motor.publish_zero()
            except Exception:
                break


def main(args=None) -> None:
    """Entry point for the amr_teleop_node ROS 2 executable."""
    rclpy.init(args=args)
    node = AmrTeleopNode()

    stop_requested = False

    def _signal_handler(_signum, _frame) -> None:
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGTERM, _signal_handler)

    try:
        while rclpy.ok() and not stop_requested:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.safe_shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
