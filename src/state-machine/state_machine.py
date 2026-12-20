"""Mission state machine driven by filtered payload sensor readings."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from enum import Enum
import math
from typing import Protocol


class MissionState(str, Enum):
    PRELAUNCH = "PRELAUNCH"
    LAUNCHED = "LAUNCHED"
    APOGEE = "APOGEE"
    UNREEF = "UNREEF"
    LAND = "LAND"


@dataclass(frozen=True)
class SensorData:
    """One coherent sensor update consumed by StateMachine.update().

    Altitude must be relative to the landing reference used for the 1,000-ft
    unreef threshold. Vertical velocity is positive upward. Acceleration is the
    calibrated three-axis accelerometer reading including gravity, and voltage
    is converted from the ADC reading.
    """

    altitude_m: float
    vertical_velocity_m_s: float
    acceleration_m_s2: tuple[float, float, float]
    supply_voltage_v: float
    payload_separated: bool = False

    def __post_init__(self) -> None:
        if len(self.acceleration_m_s2) != 3:
            raise ValueError("acceleration_m_s2 must contain exactly three axes")
        numeric_values = (
            self.altitude_m,
            self.vertical_velocity_m_s,
            self.supply_voltage_v,
            *self.acceleration_m_s2,
        )
        if not all(math.isfinite(value) for value in numeric_values):
            raise ValueError("Sensor readings must be finite")
        if self.supply_voltage_v < 0:
            raise ValueError("supply_voltage_v cannot be negative")
        if not isinstance(self.payload_separated, bool):
            raise ValueError("payload_separated must be a bool")


@dataclass(frozen=True)
class StateMachineThresholds:
    """Tunable provisional thresholds; validate them with RocketPy and SIL."""

    ema_alpha: float = 0.2
    launch_acceleration_m_s2: float = 15.0
    launch_altitude_gain_m: float = 5.0
    launch_vertical_velocity_m_s: float = 5.0
    launch_confirmation_samples: int = 10
    apogee_descent_speed_m_s: float = 1.0
    apogee_altitude_drop_m: float = 2.0
    apogee_confirmation_samples: int = 10
    separation_confirmation_samples: int = 3
    unreef_margin_ft: float = 100.0
    unreef_confirmation_samples: int = 10
    touchdown_vertical_speed_m_s: float = 0.5
    touchdown_altitude_stability_m: float = 1.0
    touchdown_stability_window_samples: int = 5
    touchdown_acceleration_min_m_s2: float = 8.5
    touchdown_acceleration_max_m_s2: float = 11.2
    touchdown_confirmation_samples: int = 20
    low_voltage_threshold_v: float = 6.0
    low_voltage_confirmation_samples: int = 5

    def __post_init__(self) -> None:
        positive_values = (
            self.launch_acceleration_m_s2,
            self.launch_altitude_gain_m,
            self.launch_vertical_velocity_m_s,
            self.apogee_descent_speed_m_s,
            self.apogee_altitude_drop_m,
            self.touchdown_vertical_speed_m_s,
            self.touchdown_altitude_stability_m,
            self.touchdown_acceleration_min_m_s2,
            self.touchdown_acceleration_max_m_s2,
            self.low_voltage_threshold_v,
        )
        if any(not math.isfinite(value) or value <= 0 for value in positive_values):
            raise ValueError("Transition thresholds must be positive finite values")
        if not math.isfinite(self.ema_alpha) or not 0 < self.ema_alpha <= 1:
            raise ValueError("ema_alpha must be greater than 0 and at most 1")
        if not math.isfinite(self.unreef_margin_ft) or not 0 <= self.unreef_margin_ft < 1000:
            raise ValueError("unreef_margin_ft must be at least 0 and less than 1000")
        if self.touchdown_acceleration_min_m_s2 >= self.touchdown_acceleration_max_m_s2:
            raise ValueError("Touchdown acceleration minimum must be below its maximum")

        sample_counts = (
            self.launch_confirmation_samples,
            self.apogee_confirmation_samples,
            self.separation_confirmation_samples,
            self.unreef_confirmation_samples,
            self.touchdown_stability_window_samples,
            self.touchdown_confirmation_samples,
            self.low_voltage_confirmation_samples,
        )
        if any(
            isinstance(count, bool) or not isinstance(count, int) or count < 1
            for count in sample_counts
        ):
            raise ValueError("Confirmation sample counts must be positive integers")


class StateMachineActions(Protocol):
    """Side effects that the state machine delegates to hardware/services."""

    def deploy_retention_mechanism(self) -> None: ...

    def start_tracking_search(self) -> None: ...

    def cut_reefing_line(self) -> None: ...

    def stop_gimbal(self) -> None: ...

    def save_recorded_footage(self) -> None: ...

    def disable_nonessential_processes(self) -> None: ...

    def keep_gps_active(self) -> None: ...


class StateMachine:
    """Track mission state and dispatch required actions on confirmed events.

    Confirmation counts are update() calls, not elapsed time. Threshold defaults
    are starting values and must be calibrated against the actual update rate,
    RocketPy trajectories, and Software-in-the-Loop results before flight.
    """

    UNREEF_ALTITUDE_FT = 1000.0
    METERS_PER_FOOT = 0.3048

    def __init__(
        self,
        actions: StateMachineActions,
        thresholds: StateMachineThresholds = StateMachineThresholds(),
    ) -> None:
        self._actions = actions
        self._thresholds = thresholds
        self._state = MissionState.PRELAUNCH
        self._consecutive_samples: dict[str, int] = {}
        self._filtered_altitude_m: float | None = None
        self._filtered_vertical_velocity_m_s: float | None = None
        self._filtered_acceleration_m_s2: float | None = None
        self._filtered_supply_voltage_v: float | None = None
        self._launch_reference_altitude_m: float | None = None
        self._peak_altitude_m: float | None = None
        self._altitude_history: deque[float] = deque(
            maxlen=thresholds.touchdown_stability_window_samples
        )
        self._separation_actions_done = False
        self._shutdown_actions_done = False

    @property
    def current_state(self) -> MissionState:
        return self._state

    def update(self, data: SensorData) -> MissionState:
        """Filter one sensor update, apply confirmed transitions, and return state."""
        (
            altitude_m,
            vertical_velocity_m_s,
            acceleration_m_s2,
            supply_voltage_v,
        ) = self._filter_sensor_data(data)
        self._altitude_history.append(altitude_m)
        self._check_low_voltage(supply_voltage_v)

        if self._state is MissionState.PRELAUNCH:
            if self._launch_reference_altitude_m is None:
                self._launch_reference_altitude_m = altitude_m
            launch_condition = (
                acceleration_m_s2 >= self._thresholds.launch_acceleration_m_s2
                and altitude_m - self._launch_reference_altitude_m
                >= self._thresholds.launch_altitude_gain_m
                and vertical_velocity_m_s
                >= self._thresholds.launch_vertical_velocity_m_s
            )
            if self._is_confirmed(
                "launch",
                launch_condition,
                self._thresholds.launch_confirmation_samples,
            ):
                self._state = MissionState.LAUNCHED
                self._peak_altitude_m = altitude_m

        elif self._state is MissionState.LAUNCHED:
            if self._peak_altitude_m is None or altitude_m > self._peak_altitude_m:
                self._peak_altitude_m = altitude_m
            apogee_condition = (
                vertical_velocity_m_s <= -self._thresholds.apogee_descent_speed_m_s
                and self._peak_altitude_m - altitude_m
                >= self._thresholds.apogee_altitude_drop_m
            )
            if self._is_confirmed(
                "apogee",
                apogee_condition,
                self._thresholds.apogee_confirmation_samples,
            ):
                self._state = MissionState.APOGEE

        elif self._state is MissionState.APOGEE:
            self._handle_payload_separation(data.payload_separated)
            unreef_altitude_m = (
                self.UNREEF_ALTITUDE_FT - self._thresholds.unreef_margin_ft
            ) * self.METERS_PER_FOOT
            if self._is_confirmed(
                "unreef",
                altitude_m <= unreef_altitude_m,
                self._thresholds.unreef_confirmation_samples,
            ):
                self._actions.cut_reefing_line()
                self._state = MissionState.UNREEF

        elif self._state is MissionState.UNREEF:
            touchdown_condition = (
                abs(vertical_velocity_m_s)
                <= self._thresholds.touchdown_vertical_speed_m_s
                and self._is_altitude_stable()
                and self._thresholds.touchdown_acceleration_min_m_s2
                <= acceleration_m_s2
                <= self._thresholds.touchdown_acceleration_max_m_s2
            )
            if self._is_confirmed(
                "touchdown",
                touchdown_condition,
                self._thresholds.touchdown_confirmation_samples,
            ):
                self._apply_shutdown_actions()
                self._actions.keep_gps_active()
                self._state = MissionState.LAND

        return self._state

    def _filter_sensor_data(self, data: SensorData) -> tuple[float, float, float, float]:
        acceleration_magnitude = math.sqrt(
            sum(component * component for component in data.acceleration_m_s2)
        )
        alpha = self._thresholds.ema_alpha
        self._filtered_altitude_m = self._ema(
            self._filtered_altitude_m, data.altitude_m, alpha
        )
        self._filtered_vertical_velocity_m_s = self._ema(
            self._filtered_vertical_velocity_m_s,
            data.vertical_velocity_m_s,
            alpha,
        )
        self._filtered_acceleration_m_s2 = self._ema(
            self._filtered_acceleration_m_s2,
            acceleration_magnitude,
            alpha,
        )
        self._filtered_supply_voltage_v = self._ema(
            self._filtered_supply_voltage_v,
            data.supply_voltage_v,
            alpha,
        )
        if self._launch_reference_altitude_m is None:
            self._launch_reference_altitude_m = self._filtered_altitude_m
        return (
            self._filtered_altitude_m,
            self._filtered_vertical_velocity_m_s,
            self._filtered_acceleration_m_s2,
            self._filtered_supply_voltage_v,
        )

    @staticmethod
    def _ema(previous: float | None, current: float, alpha: float) -> float:
        if previous is None:
            return current
        return alpha * current + (1 - alpha) * previous

    def _is_confirmed(self, condition: str, is_true: bool, required_samples: int) -> bool:
        if is_true:
            self._consecutive_samples[condition] = (
                self._consecutive_samples.get(condition, 0) + 1
            )
        else:
            self._consecutive_samples[condition] = 0
        return self._consecutive_samples[condition] >= required_samples

    def _is_altitude_stable(self) -> bool:
        if len(self._altitude_history) < self._thresholds.touchdown_stability_window_samples:
            return False
        return (
            max(self._altitude_history) - min(self._altitude_history)
            <= self._thresholds.touchdown_altitude_stability_m
        )

    def _handle_payload_separation(self, payload_separated: bool) -> None:
        if self._separation_actions_done:
            return
        confirmed = self._is_confirmed(
            "separation",
            payload_separated,
            self._thresholds.separation_confirmation_samples,
        )
        if confirmed:
            self._actions.deploy_retention_mechanism()
            self._actions.start_tracking_search()
            self._separation_actions_done = True

    def _check_low_voltage(self, voltage_v: float) -> None:
        if self._shutdown_actions_done:
            return
        low_voltage = voltage_v < self._thresholds.low_voltage_threshold_v
        if self._is_confirmed(
            "low_voltage",
            low_voltage,
            self._thresholds.low_voltage_confirmation_samples,
        ):
            self._apply_shutdown_actions()

    def _apply_shutdown_actions(self) -> None:
        if self._shutdown_actions_done:
            return
        self._actions.stop_gimbal()
        self._actions.save_recorded_footage()
        self._actions.disable_nonessential_processes()
        self._shutdown_actions_done = True
