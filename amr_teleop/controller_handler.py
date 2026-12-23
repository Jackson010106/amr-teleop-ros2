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

"""Controller input parsing, normalization, and validation logic."""

from dataclasses import dataclass
import math
from typing import Optional, Sequence


@dataclass(frozen=True)
class ControllerConfig:
    """Axis and button mapping configuration for sensor_msgs/Joy inputs."""

    forward_trigger_axis: int = 5
    reverse_trigger_axis: int = 2
    steering_axis: int = 0
    trigger_rest_value: float = 1.0
    trigger_full_value: float = -1.0
    steering_sign: float = 1.0
    arm_toggle_button: int = 9
    deadman_button: int = 4
    emergency_disable_button: int = 1
    forward_trigger_button: Optional[int] = 7
    reverse_trigger_button: Optional[int] = 6
    axis_range_tolerance: float = 1.05
    conflict_threshold: float = 0.05


@dataclass(frozen=True)
class ControllerSample:
    """Normalized and validated snapshot from one Joy message."""

    valid: bool
    reason: str
    forward_raw: float = 0.0
    reverse_raw: float = 0.0
    steering_raw: float = 0.0
    trigger_conflict: bool = False
    triggers_active: bool = False
    arm_toggle_pressed: bool = False
    arm_toggle_held: bool = False
    deadman_held: bool = False
    emergency_disable_held: bool = False


class ControllerHandler:
    """Parse raw Joy axes/buttons into validated, normalized samples."""

    def __init__(self, config: Optional[ControllerConfig] = None) -> None:
        """Initialize the handler with a controller configuration."""
        self.config = config or ControllerConfig()
        span = self.config.trigger_full_value - self.config.trigger_rest_value
        if math.isclose(span, 0.0, abs_tol=1e-9):
            raise ValueError('trigger_full_value and trigger_rest_value must differ')
        self._trigger_span = span
        self._prev_arm_btn = False
        self._require_arm_release = False

    def require_arm_release(self) -> None:
        """Require the arm toggle button to be released before next rising edge."""
        self._require_arm_release = True
        self._prev_arm_btn = False

    def parse(
        self,
        axes: Sequence[float],
        buttons: Sequence[int],
    ) -> ControllerSample:
        """Validate and normalize one raw Joy axes/buttons pair."""
        cfg = self.config
        required_axes = (
            cfg.forward_trigger_axis,
            cfg.reverse_trigger_axis,
            cfg.steering_axis,
        )
        if min(required_axes) < 0 or max(required_axes) >= len(axes):
            self._prev_arm_btn = False
            return ControllerSample(valid=False, reason='missing_required_axis')

        required_buttons = (
            cfg.arm_toggle_button,
            cfg.deadman_button,
            cfg.emergency_disable_button,
        )
        if min(required_buttons) < 0 or max(required_buttons) >= len(buttons):
            self._prev_arm_btn = False
            return ControllerSample(valid=False, reason='missing_required_button')

        disable_held = self._is_button_pressed(buttons[cfg.emergency_disable_button])
        arm_held = self._is_button_pressed(buttons[cfg.arm_toggle_button])
        deadman_held = self._is_button_pressed(buttons[cfg.deadman_button])

        if disable_held is None or arm_held is None or deadman_held is None:
            self._prev_arm_btn = False
            return ControllerSample(
                valid=False,
                reason='invalid_button_value',
                emergency_disable_held=bool(disable_held),
            )

        fwd_axis = float(axes[cfg.forward_trigger_axis])
        rev_axis = float(axes[cfg.reverse_trigger_axis])
        steer_axis = float(axes[cfg.steering_axis])

        for name, val in (
            ('forward_trigger', fwd_axis),
            ('reverse_trigger', rev_axis),
            ('steering', steer_axis),
        ):
            if not math.isfinite(val) or abs(val) > cfg.axis_range_tolerance:
                self._prev_arm_btn = arm_held
                return ControllerSample(
                    valid=False,
                    reason=f'invalid_axis_{name}',
                    emergency_disable_held=disable_held,
                )

        forward_norm = self._normalize_trigger(fwd_axis)
        reverse_norm = self._normalize_trigger(rev_axis)
        steering_norm = self._clamp(steer_axis * cfg.steering_sign, -1.0, 1.0)

        conflict = (
            forward_norm > cfg.conflict_threshold
            and reverse_norm > cfg.conflict_threshold
        )
        triggers_active = (
            forward_norm > cfg.conflict_threshold
            or reverse_norm > cfg.conflict_threshold
        )

        if self._require_arm_release:
            arm_pressed = False
            if not arm_held:
                self._require_arm_release = False
        else:
            arm_pressed = arm_held and not self._prev_arm_btn
        self._prev_arm_btn = arm_held

        reason = 'trigger_conflict' if conflict else 'ok'
        return ControllerSample(
            valid=True,
            reason=reason,
            forward_raw=forward_norm,
            reverse_raw=reverse_norm,
            steering_raw=steering_norm,
            trigger_conflict=conflict,
            triggers_active=triggers_active,
            arm_toggle_pressed=arm_pressed,
            arm_toggle_held=arm_held,
            deadman_held=deadman_held,
            emergency_disable_held=disable_held,
        )

    def _normalize_trigger(self, raw_value: float) -> float:
        """Map trigger axis from [rest, full] into [0.0, 1.0]."""
        normalized = (raw_value - self.config.trigger_rest_value) / self._trigger_span
        return self._clamp(normalized, 0.0, 1.0)

    @staticmethod
    def _is_button_pressed(raw_value: int) -> Optional[bool]:
        """Convert a button value into bool, returning None if invalid."""
        if isinstance(raw_value, bool):
            return raw_value
        if isinstance(raw_value, int) and raw_value in (0, 1):
            return raw_value == 1
        return None

    @staticmethod
    def _clamp(value: float, low: float, high: float) -> float:
        """Clamp value to the closed interval [low, high]."""
        return max(low, min(high, value))
