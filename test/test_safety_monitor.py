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

"""Unit tests for SafetyMonitor."""

from amr_teleop.controller_handler import ControllerSample
from amr_teleop.safety_monitor import SafetyConfig, SafetyMonitor, SafetyState


def _sample(
    valid=True,
    arm_pressed=False,
    deadman=False,
    disable=False,
    triggers_active=False,
):
    """Build a ControllerSample fixture for safety tests."""
    return ControllerSample(
        valid=valid,
        reason='ok' if valid else 'invalid_axis',
        arm_toggle_pressed=arm_pressed,
        deadman_held=deadman,
        emergency_disable_held=disable,
        triggers_active=triggers_active,
    )


def test_starts_disarmed_no_data():
    """Monitor boots DISARMED and never allows motion without data."""
    mon = SafetyMonitor()
    status = mon.update(now_sec=1.0, sample=None, last_joy_time_sec=None)
    assert status.state == SafetyState.DISARMED
    assert status.allow_motion is False


def test_arm_deadman_and_disarm_cycle():
    """Motion requires both arm toggle and held deadman button."""
    mon = SafetyMonitor()

    # Arm with triggers released -> ARMED_IDLE (still no motion)
    s = mon.update(1.0, _sample(arm_pressed=True), 1.0)
    assert s.state == SafetyState.ARMED_IDLE
    assert s.allow_motion is False

    # Hold deadman -> ACTIVE
    s = mon.update(1.1, _sample(deadman=True), 1.1)
    assert s.state == SafetyState.ACTIVE
    assert s.allow_motion is True

    # Release deadman -> ARMED_IDLE (no motion)
    s = mon.update(1.2, _sample(deadman=False), 1.2)
    assert s.state == SafetyState.ARMED_IDLE
    assert s.allow_motion is False

    # Toggle disarm -> DISARMED
    s = mon.update(1.3, _sample(arm_pressed=True), 1.3)
    assert s.state == SafetyState.DISARMED
    assert s.allow_motion is False


def test_cannot_arm_with_triggers_pressed():
    """Anti-runaway interlock rejects arming while R2 or L2 is pressed."""
    mon = SafetyMonitor()
    s = mon.update(1.0, _sample(arm_pressed=True, triggers_active=True), 1.0)
    assert s.state == SafetyState.DISARMED
    assert s.allow_motion is False
    assert s.reason == 'arm_rejected_triggers_active'


def test_timeout_fault_and_no_auto_resume():
    """Stale /joy enters FAULT_STOP and reconnect stays DISARMED."""
    mon = SafetyMonitor(SafetyConfig(controller_timeout_sec=0.5, command_timeout_sec=0.5))
    mon.update(1.0, _sample(arm_pressed=True), 1.0)
    mon.update(1.1, _sample(deadman=True), 1.1)

    # Controller goes silent for 0.6s -> FAULT_STOP
    s = mon.update(1.7, _sample(deadman=True), 1.1)
    assert s.state == SafetyState.FAULT_STOP
    assert s.allow_motion is False
    assert s.entered_fault is True

    # Controller reconnects with deadman still held -> must stay DISARMED!
    s = mon.update(2.0, _sample(deadman=True), 2.0)
    assert s.state == SafetyState.DISARMED
    assert s.allow_motion is False


def test_emergency_disable_and_software_disabled():
    """Emergency disable button or software_enabled=False forces DISARMED."""
    mon = SafetyMonitor()
    mon.update(1.0, _sample(arm_pressed=True), 1.0)
    mon.update(1.1, _sample(deadman=True), 1.1)

    s = mon.update(1.2, _sample(deadman=True, disable=True), 1.2)
    assert s.state == SafetyState.DISARMED
    assert s.allow_motion is False

    mon_off = SafetyMonitor(SafetyConfig(software_enabled=False))
    s = mon_off.update(1.0, _sample(arm_pressed=True, deadman=True), 1.0)
    assert s.state == SafetyState.DISARMED
    assert s.allow_motion is False
    assert s.reason == 'software_disabled'
