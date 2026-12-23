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

"""Velocity mapping, dead zones, filtering, and slew-rate limiting."""

from dataclasses import dataclass
import math
from typing import Optional

from amr_teleop.controller_handler import ControllerSample


@dataclass(frozen=True)
class VelocityMapperConfig:
    """Velocity scaling, conditioning, and acceleration limit configuration."""

    max_forward_speed: float = 0.25
    max_reverse_speed: float = 0.15
    max_angular_velocity: float = 0.60
    trigger_deadzone: float = 0.05
    joystick_deadzone: float = 0.05
    steering_sensitivity: float = 1.0
    steering_expo: float = 1.0
    input_filter_alpha: float = 0.35
    linear_accel_limit: float = 0.40
    linear_decel_limit: float = 0.80
    angular_accel_limit: float = 1.00
    angular_decel_limit: float = 2.00
    reverse_enabled: bool = True
    invert_steering_in_reverse: bool = False
    zero_angular_on_conflict: bool = True


@dataclass(frozen=True)
class VelocityCommand:
    """Differential-drive velocity command (lateral velocity is always zero)."""

    linear_x: float = 0.0
    angular_z: float = 0.0


def apply_deadzone(value: float, deadzone: float) -> float:
    """Apply a symmetric dead zone with linear rescaling past the threshold."""
    if not math.isfinite(value):
        return 0.0
    dz = max(0.0, min(0.95, deadzone))
    magnitude = abs(value)
    if magnitude <= dz:
        return 0.0
    scaled = (magnitude - dz) / (1.0 - dz)
    scaled = min(1.0, scaled)
    return math.copysign(scaled, value)


def slew_limit(
    current: float,
    target: float,
    accel_limit: float,
    decel_limit: float,
    dt: float,
) -> float:
    """Limit velocity rate of change with separate accel and decel limits."""
    if dt <= 0.0 or not math.isfinite(dt):
        return current
    if not math.isfinite(target):
        return 0.0

    accelerating = (
        abs(target) > abs(current)
        and (math.isclose(current, 0.0, abs_tol=1e-9) or current * target > 0.0)
    )
    limit = accel_limit if accelerating else decel_limit
    if limit <= 0.0:
        return target

    max_delta = limit * dt
    delta = target - current
    if abs(delta) <= max_delta:
        return target
    return current + math.copysign(max_delta, delta)


class VelocityMapper:
    """Convert normalized controller samples into smoothed velocity commands."""

    _ZERO_SNAP = 1e-4

    def __init__(self, config: Optional[VelocityMapperConfig] = None) -> None:
        """Initialize the velocity mapper and zero internal filter states."""
        self.config = config or VelocityMapperConfig()
        self._filtered_linear = 0.0
        self._filtered_angular = 0.0
        self._current_linear = 0.0
        self._current_angular = 0.0

    def reset(self) -> None:
        """Immediately reset internal filter and ramp states to zero."""
        self._filtered_linear = 0.0
        self._filtered_angular = 0.0
        self._current_linear = 0.0
        self._current_angular = 0.0

    def compute_targets(self, sample: ControllerSample) -> VelocityCommand:
        """Compute unfiltered, non-ramped target velocity from a sample."""
        cfg = self.config
        if not sample.valid:
            return VelocityCommand(0.0, 0.0)

        fwd = apply_deadzone(sample.forward_raw, cfg.trigger_deadzone)
        rev = apply_deadzone(sample.reverse_raw, cfg.trigger_deadzone)
        conflict = sample.trigger_conflict or (fwd > 0.0 and rev > 0.0)

        if conflict:
            target_linear = 0.0
        elif fwd > 0.0:
            target_linear = fwd * cfg.max_forward_speed
        elif rev > 0.0 and cfg.reverse_enabled:
            target_linear = -rev * cfg.max_reverse_speed
        else:
            target_linear = 0.0

        if conflict and cfg.zero_angular_on_conflict:
            target_angular = 0.0
        else:
            steer = apply_deadzone(sample.steering_raw, cfg.joystick_deadzone)
            expo = max(0.1, cfg.steering_expo)
            curved = math.copysign(abs(steer) ** expo, steer)
            scaled = max(-1.0, min(1.0, curved * cfg.steering_sensitivity))
            if cfg.invert_steering_in_reverse and target_linear < 0.0:
                scaled = -scaled
            target_angular = scaled * cfg.max_angular_velocity

        return VelocityCommand(linear_x=target_linear, angular_z=target_angular)

    def update(self, sample: ControllerSample, dt: float) -> VelocityCommand:
        """Compute filtered and slew-rate-limited velocity command."""
        cfg = self.config
        target = self.compute_targets(sample)

        alpha = max(0.0, min(1.0, cfg.input_filter_alpha))
        self._filtered_linear = (
            alpha * target.linear_x + (1.0 - alpha) * self._filtered_linear
        )
        self._filtered_angular = (
            alpha * target.angular_z + (1.0 - alpha) * self._filtered_angular
        )

        if (
            math.isclose(target.linear_x, 0.0, abs_tol=1e-9)
            and abs(self._filtered_linear) < self._ZERO_SNAP
        ):
            self._filtered_linear = 0.0
        if (
            math.isclose(target.angular_z, 0.0, abs_tol=1e-9)
            and abs(self._filtered_angular) < self._ZERO_SNAP
        ):
            self._filtered_angular = 0.0

        self._current_linear = slew_limit(
            self._current_linear,
            self._filtered_linear,
            cfg.linear_accel_limit,
            cfg.linear_decel_limit,
            dt,
        )
        self._current_angular = slew_limit(
            self._current_angular,
            self._filtered_angular,
            cfg.angular_accel_limit,
            cfg.angular_decel_limit,
            dt,
        )

        clamped_linear = max(
            -cfg.max_reverse_speed,
            min(cfg.max_forward_speed, self._current_linear),
        )
        clamped_angular = max(
            -cfg.max_angular_velocity,
            min(cfg.max_angular_velocity, self._current_angular),
        )
        return VelocityCommand(linear_x=clamped_linear, angular_z=clamped_angular)
