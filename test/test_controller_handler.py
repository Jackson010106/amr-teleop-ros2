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

"""Unit tests for ControllerHandler."""

import math

from amr_teleop.controller_handler import ControllerConfig, ControllerHandler
import pytest


def _rest_axes():
    """Return verified resting axes for Zebronics Max Link Pro (PS4 mode)."""
    return [-0.004, -0.004, 1.0, -0.004, -0.004, 1.0, 0.0, 0.0]


def _rest_buttons():
    """Return 13 released buttons."""
    return [0] * 13


def test_rest_state():
    """Resting triggers at +1.0 normalize to 0.0 with no conflict."""
    handler = ControllerHandler()
    sample = handler.parse(_rest_axes(), _rest_buttons())
    assert sample.valid is True
    assert sample.forward_raw == pytest.approx(0.0)
    assert sample.reverse_raw == pytest.approx(0.0)
    assert sample.steering_raw == pytest.approx(-0.004)
    assert sample.trigger_conflict is False
    assert sample.triggers_active is False


def test_r2_forward_and_l2_reverse_normalization():
    """Verify analog trigger mapping from +1.0 (rest) to -1.0 (full)."""
    handler = ControllerHandler()

    axes = _rest_axes()
    axes[5] = 0.0  # R2 half press
    sample = handler.parse(axes, _rest_buttons())
    assert sample.forward_raw == pytest.approx(0.5)
    assert sample.reverse_raw == pytest.approx(0.0)
    assert sample.triggers_active is True

    axes[5] = -1.0  # R2 full press
    sample = handler.parse(axes, _rest_buttons())
    assert sample.forward_raw == pytest.approx(1.0)

    axes = _rest_axes()
    axes[2] = -0.5  # L2 75% press
    sample = handler.parse(axes, _rest_buttons())
    assert sample.reverse_raw == pytest.approx(0.75)
    assert sample.forward_raw == pytest.approx(0.0)


def test_simultaneous_trigger_conflict():
    """Pressing R2 and L2 together flags trigger_conflict."""
    handler = ControllerHandler()
    axes = _rest_axes()
    axes[5] = 0.0
    axes[2] = 0.0
    sample = handler.parse(axes, _rest_buttons())
    assert sample.valid is True
    assert sample.trigger_conflict is True


def test_arm_toggle_rising_edge_and_release_lock():
    """Arm toggle triggers once per press and honors require_arm_release."""
    handler = ControllerHandler()
    btns = _rest_buttons()
    btns[9] = 1

    s1 = handler.parse(_rest_axes(), btns)
    assert s1.arm_toggle_pressed is True
    s2 = handler.parse(_rest_axes(), btns)
    assert s2.arm_toggle_pressed is False

    handler.require_arm_release()
    s3 = handler.parse(_rest_axes(), btns)
    assert s3.arm_toggle_pressed is False

    # Release then press again.
    handler.parse(_rest_axes(), _rest_buttons())
    s4 = handler.parse(_rest_axes(), btns)
    assert s4.arm_toggle_pressed is True


def test_invalid_inputs_rejected():
    """Reject NaN, Inf, out-of-range axes, and short arrays."""
    handler = ControllerHandler()

    axes = _rest_axes()
    axes[5] = math.nan
    assert handler.parse(axes, _rest_buttons()).valid is False

    axes = _rest_axes()
    axes[0] = math.inf
    assert handler.parse(axes, _rest_buttons()).valid is False

    axes = _rest_axes()
    axes[2] = 2.0
    assert handler.parse(axes, _rest_buttons()).valid is False

    assert handler.parse([0.0, 0.0], _rest_buttons()).valid is False
    assert handler.parse(_rest_axes(), [0, 0]).valid is False


def test_zero_trigger_span_raises():
    """Reject degenerate trigger configuration."""
    with pytest.raises(ValueError):
        ControllerHandler(
            ControllerConfig(trigger_rest_value=1.0, trigger_full_value=1.0)
        )
