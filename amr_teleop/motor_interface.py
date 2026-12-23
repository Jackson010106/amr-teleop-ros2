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

"""ROS 2 velocity command publisher adapter (Twist and TwistStamped)."""

from amr_teleop.velocity_mapper import VelocityCommand
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node


class MotorInterface:
    """Publish differential-drive velocity commands with test-mode isolation."""

    def __init__(
        self,
        node: Node,
        command_topic: str,
        test_command_topic: str,
        test_mode: bool = True,
        command_msg_type: str = 'twist',
        command_frame_id: str = 'base_link',
        qos_depth: int = 10,
    ) -> None:
        """Create the velocity publisher on either test or real motor topic."""
        msg_type = command_msg_type.strip().lower()
        if msg_type not in ('twist', 'twist_stamped'):
            raise ValueError(
                f"Unsupported command_msg_type '{command_msg_type}'. "
                "Use 'twist' or 'twist_stamped'."
            )

        self._node = node
        self._msg_type = msg_type
        self._frame_id = command_frame_id
        self.test_mode = test_mode
        self.active_topic = test_command_topic if test_mode else command_topic

        if not self.active_topic or not self.active_topic.strip():
            raise ValueError('Active command topic must be a non-empty string')

        ros_cls = Twist if msg_type == 'twist' else TwistStamped
        # In test_mode, never create a publisher on the real motor topic.
        self._publisher = node.create_publisher(ros_cls, self.active_topic, qos_depth)

    def publish(self, command: VelocityCommand) -> None:
        """Publish a differential-drive velocity command (lateral y locked to 0)."""
        if self._msg_type == 'twist':
            msg = Twist()
            msg.linear.x = float(command.linear_x)
            msg.linear.y = 0.0
            msg.linear.z = 0.0
            msg.angular.x = 0.0
            msg.angular.y = 0.0
            msg.angular.z = float(command.angular_z)
        else:
            msg = TwistStamped()
            msg.header.stamp = self._node.get_clock().now().to_msg()
            msg.header.frame_id = self._frame_id
            msg.twist.linear.x = float(command.linear_x)
            msg.twist.linear.y = 0.0
            msg.twist.linear.z = 0.0
            msg.twist.angular.x = 0.0
            msg.twist.angular.y = 0.0
            msg.twist.angular.z = float(command.angular_z)

        self._publisher.publish(msg)

    def publish_zero(self) -> None:
        """Publish an explicit zero-velocity command."""
        self.publish(VelocityCommand(linear_x=0.0, angular_z=0.0))
