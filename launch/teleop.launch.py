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

"""Launch file for joy_node and amr_teleop_node."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build_teleop_node(context):
    """Build the amr_teleop_node action with optional topic override."""
    config_file = LaunchConfiguration('config_file').perform(context)
    test_mode_raw = LaunchConfiguration('test_mode').perform(context).strip().lower()
    test_mode = test_mode_raw in ('true', '1', 'yes')
    command_topic = LaunchConfiguration('command_topic').perform(context).strip()

    params = [config_file, {'test_mode': test_mode}]
    if command_topic:
        params.append({'command_topic': command_topic})

    return [
        Node(
            package='amr_teleop',
            executable='teleop_node',
            name='amr_teleop_node',
            output='screen',
            parameters=params,
        )
    ]


def generate_launch_description() -> LaunchDescription:
    """Create the launch description for AMR gamepad teleoperation."""
    pkg_share = get_package_share_directory('amr_teleop')
    default_config = os.path.join(pkg_share, 'config', 'teleop.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=default_config,
            description='Path to the teleoperation YAML configuration file.',
        ),
        DeclareLaunchArgument(
            'test_mode',
            default_value='true',
            description='Publish only to test_command_topic when true (safe dry-run).',
        ),
        DeclareLaunchArgument(
            'launch_joy',
            default_value='true',
            description='Launch ros2 joy_node alongside amr_teleop_node.',
        ),
        DeclareLaunchArgument(
            'command_topic',
            default_value='',
            description='Optional override for command_topic (used when test_mode=false).',
        ),
        # Keep joy_node deadzone at 0.0 because R2/L2 triggers rest at +1.0.
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen',
            condition=IfCondition(LaunchConfiguration('launch_joy')),
            parameters=[{
                'deadzone': 0.0,
                'autorepeat_rate': 20.0,
            }],
        ),
        OpaqueFunction(function=_build_teleop_node),
    ])
