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

"""Software safety state machine for teleoperation without a hardware E-stop."""

from dataclasses import dataclass
from enum import Enum
from typing import Optional

from amr_teleop.controller_handler import ControllerSample


class SafetyState(Enum):
    """Operational safety states for the teleoperation node."""

    DISARMED = 'DISARMED'
    ARMED_IDLE = 'ARMED_IDLE'
    ACTIVE = 'ACTIVE'
    FAULT_STOP = 'FAULT_STOP'


@dataclass(frozen=True)
class SafetyConfig:
    """Timeout and interlock parameters for the safety monitor."""

    software_enabled: bool = True
    controller_timeout_sec: float = 0.50
    command_timeout_sec: float = 0.50
    require_triggers_released_to_arm: bool = True


@dataclass(frozen=True)
class SafetyStatus:
    """Result of one safety monitor evaluation."""

    state: SafetyState
    allow_motion: bool
    reason: str
    entered_fault: bool = False


class SafetyMonitor:
    """Enforce arm/deadman double interlock, timeouts, and fault lockout."""

    def __init__(self, config: Optional[SafetyConfig] = None) -> None:
        """Start the safety monitor in the safe DISARMED state."""
        self.config = config or SafetyConfig()
        self.state = SafetyState.DISARMED

    def force_disarm(self, reason: str = 'forced_disarm') -> SafetyStatus:
        """Force an immediate transition into DISARMED."""
        self.state = SafetyState.DISARMED
        return SafetyStatus(
            state=self.state,
            allow_motion=False,
            reason=reason,
        )

    def update(
        self,
        now_sec: float,
        sample: Optional[ControllerSample],
        last_joy_time_sec: Optional[float],
    ) -> SafetyStatus:
        """Evaluate current controller freshness and transition safety state."""
        cfg = self.config
        if not cfg.software_enabled:
            self.state = SafetyState.DISARMED
            return SafetyStatus(
                state=self.state,
                allow_motion=False,
                reason='software_disabled',
            )

        if sample is not None and sample.emergency_disable_held:
            self.state = SafetyState.DISARMED
            return SafetyStatus(
                state=self.state,
                allow_motion=False,
                reason='emergency_disable',
            )

        if last_joy_time_sec is None:
            self.state = SafetyState.DISARMED
            return SafetyStatus(
                state=self.state,
                allow_motion=False,
                reason='no_controller_data',
            )

        timeout_sec = min(cfg.controller_timeout_sec, cfg.command_timeout_sec)
        age = now_sec - last_joy_time_sec
        if age < 0.0 or age > timeout_sec:
            return self._handle_fault('controller_timeout')

        if sample is None or not sample.valid:
            reason = sample.reason if sample is not None else 'missing_sample'
            return self._handle_fault(reason)

        if self.state == SafetyState.FAULT_STOP:
            # Never auto-resume after a disconnect or fault.
            self.state = SafetyState.DISARMED
            return SafetyStatus(
                state=self.state,
                allow_motion=False,
                reason='fault_cleared_disarmed',
            )

        if self.state == SafetyState.DISARMED:
            if sample.arm_toggle_pressed:
                if cfg.require_triggers_released_to_arm and sample.triggers_active:
                    return SafetyStatus(
                        state=self.state,
                        allow_motion=False,
                        reason='arm_rejected_triggers_active',
                    )
                self.state = SafetyState.ARMED_IDLE
                return SafetyStatus(
                    state=self.state,
                    allow_motion=False,
                    reason='armed_waiting_deadman',
                )
            return SafetyStatus(
                state=self.state,
                allow_motion=False,
                reason='disarmed',
            )

        if self.state == SafetyState.ARMED_IDLE:
            if sample.arm_toggle_pressed:
                self.state = SafetyState.DISARMED
                return SafetyStatus(
                    state=self.state,
                    allow_motion=False,
                    reason='disarmed_by_toggle',
                )
            if sample.deadman_held:
                self.state = SafetyState.ACTIVE
                return SafetyStatus(
                    state=self.state,
                    allow_motion=True,
                    reason='active',
                )
            return SafetyStatus(
                state=self.state,
                allow_motion=False,
                reason='armed_waiting_deadman',
            )

        # ACTIVE state
        if sample.arm_toggle_pressed:
            self.state = SafetyState.DISARMED
            return SafetyStatus(
                state=self.state,
                allow_motion=False,
                reason='disarmed_by_toggle',
            )
        if not sample.deadman_held:
            self.state = SafetyState.ARMED_IDLE
            return SafetyStatus(
                state=self.state,
                allow_motion=False,
                reason='deadman_released',
            )
        return SafetyStatus(
            state=self.state,
            allow_motion=True,
            reason='active',
        )

    def _handle_fault(self, reason: str) -> SafetyStatus:
        """Transition armed/active states into FAULT_STOP; keep safe states zeroed."""
        entered_fault = False
        if self.state in (SafetyState.ARMED_IDLE, SafetyState.ACTIVE):
            self.state = SafetyState.FAULT_STOP
            entered_fault = True
        return SafetyStatus(
            state=self.state,
            allow_motion=False,
            reason=reason,
            entered_fault=entered_fault,
        )
