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

"""Unit tests for VelocityMapper."""

from amr_teleop.controller_handler import ControllerSample
from amr_teleop.velocity_mapper import (
    apply_deadzone,
    slew_limit,
    VelocityMapper,
    VelocityMapperConfig,
)
import pytest


def _sample(fwd=0.0, rev=0.0, steer=0.0, conflict=False, valid=True):
    """Build a ControllerSample test fixture."""
    return ControllerSample(
        valid=valid,
        reason='ok' if valid else 'invalid',
        forward_raw=fwd,
        reverse_raw=rev,
        steering_raw=steer,
        trigger_conflict=conflict,
        triggers_active=(fwd > 0.05 or rev > 0.05),
    )


def test_deadzone_clears_resting_bias():
    """Small resting stick noise maps cleanly to 0.0."""
    assert apply_deadzone(-0.004, 0.05) == 0.0
    assert apply_deadzone(0.05, 0.05) == 0.0
    assert apply_deadzone(1.0, 0.05) == pytest.approx(1.0)
    assert apply_deadzone(-1.0, 0.05) == pytest.approx(-1.0)


def test_simultaneous_forward_and_steering():
    """R2 + Left Stick Right yields forward linear and negative angular."""
    mapper = VelocityMapper()
    target = mapper.compute_targets(_sample(fwd=1.0, steer=-1.0))
    assert target.linear_x == pytest.approx(0.25)
    assert target.angular_z == pytest.approx(-0.60)

    # R2 + Left Stick Left -> forward + positive angular (CCW left turn)
    target_left = mapper.compute_targets(_sample(fwd=1.0, steer=0.525))
    assert target_left.linear_x == pytest.approx(0.25)
    assert target_left.angular_z == pytest.approx(0.30)


def test_simultaneous_reverse_and_steering():
    """L2 + Left Stick produces reverse linear and proportional angular."""
    mapper = VelocityMapper()
    target = mapper.compute_targets(_sample(rev=1.0, steer=1.0))
    assert target.linear_x == pytest.approx(-0.15)
    assert target.angular_z == pytest.approx(0.60)

    # Optional car-style steering inversion in reverse
    inv_mapper = VelocityMapper(
        VelocityMapperConfig(invert_steering_in_reverse=True)
    )
    inv_target = inv_mapper.compute_targets(_sample(rev=1.0, steer=1.0))
    assert inv_target.linear_x == pytest.approx(-0.15)
    assert inv_target.angular_z == pytest.approx(-0.60)


def test_reverse_disabled():
    """When reverse_enabled is False, L2 produces zero linear velocity."""
    mapper = VelocityMapper(VelocityMapperConfig(reverse_enabled=False))
    target = mapper.compute_targets(_sample(rev=1.0, steer=0.0))
    assert target.linear_x == 0.0


def test_conflicting_triggers_zero_velocity():
    """Simultaneous R2 and L2 commands zero linear velocity (and angular if configured)."""
    mapper = VelocityMapper(VelocityMapperConfig(zero_angular_on_conflict=True))
    target = mapper.compute_targets(_sample(fwd=0.8, rev=0.8, steer=1.0, conflict=True))
    assert target.linear_x == 0.0
    assert target.angular_z == 0.0

    mapper_allow_turn = VelocityMapper(
        VelocityMapperConfig(zero_angular_on_conflict=False)
    )
    target_turn = mapper_allow_turn.compute_targets(
        _sample(fwd=0.8, rev=0.8, steer=1.0, conflict=True)
    )
    assert target_turn.linear_x == 0.0
    assert target_turn.angular_z == pytest.approx(0.60)


def test_slew_limit_accel_and_decel():
    """Acceleration and deceleration enforce separate rate limits."""
    assert slew_limit(0.0, 1.0, accel_limit=0.4, decel_limit=0.8, dt=0.5) == pytest.approx(
        0.2
    )
    assert slew_limit(1.0, 0.0, accel_limit=0.4, decel_limit=0.8, dt=0.5) == pytest.approx(
        0.6
    )


def test_filter_and_reset():
    """Mapper smooths commands and reset clears internal state immediately."""
    mapper = VelocityMapper()
    cmd = mapper.update(_sample(fwd=1.0, steer=1.0), dt=0.1)
    assert 0.0 < cmd.linear_x < 0.25
    assert 0.0 < cmd.angular_z < 0.60

    mapper.reset()
    zero = mapper.update(_sample(fwd=0.0, steer=0.0), dt=0.1)
    assert zero.linear_x == 0.0
    assert zero.angular_z == 0.0
