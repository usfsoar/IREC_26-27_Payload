import pytest

from src.state_machine.state_machine import (
    MissionState,
    SensorData,
    StateMachine,
    StateMachineThresholds,
)


class FakeActions:
    def __init__(self) -> None:
        self.events: list[str] = []

    def deploy_retention_mechanism(self) -> None:
        self.events.append("deploy")

    def start_tracking_search(self) -> None:
        self.events.append("tracking")

    def cut_reefing_line(self) -> None:
        self.events.append("cut_reefing_line")

    def stop_gimbal(self) -> None:
        self.events.append("stop_gimbal")

    def save_recorded_footage(self) -> None:
        self.events.append("save_footage")

    def disable_nonessential_processes(self) -> None:
        self.events.append("disable_nonessential")

    def keep_gps_active(self) -> None:
        self.events.append("keep_gps_active")


def readings(
    *,
    altitude_m: float = 1000.0,
    vertical_velocity_m_s: float = 0.0,
    acceleration_m_s2: tuple[float, float, float] = (0.0, 0.0, 9.81),
    supply_voltage_v: float = 7.4,
    payload_separated: bool = False,
) -> SensorData:
    return SensorData(
        altitude_m=altitude_m,
        vertical_velocity_m_s=vertical_velocity_m_s,
        acceleration_m_s2=acceleration_m_s2,
        supply_voltage_v=supply_voltage_v,
        payload_separated=payload_separated,
    )


def fast_thresholds(**overrides: object) -> StateMachineThresholds:
    values: dict[str, object] = {
        "ema_alpha": 1.0,
        "launch_confirmation_samples": 2,
        "apogee_confirmation_samples": 2,
        "separation_confirmation_samples": 2,
        "unreef_confirmation_samples": 2,
        "touchdown_stability_window_samples": 2,
        "touchdown_confirmation_samples": 3,
        "low_voltage_confirmation_samples": 2,
    }
    values.update(overrides)
    return StateMachineThresholds(**values)  # type: ignore[arg-type]


def launch_and_apogee(
    actions: FakeActions,
    thresholds: StateMachineThresholds,
) -> StateMachine:
    machine = StateMachine(actions, thresholds)
    machine.update(readings(altitude_m=1000.0))
    for _ in range(thresholds.launch_confirmation_samples):
        machine.update(
            readings(
                altitude_m=1010.0,
                vertical_velocity_m_s=10.0,
                acceleration_m_s2=(0.0, 0.0, 20.0),
            )
        )
    assert machine.current_state is MissionState.LAUNCHED
    machine.update(
        readings(
            altitude_m=1500.0,
            vertical_velocity_m_s=20.0,
            acceleration_m_s2=(0.0, 0.0, 20.0),
        )
    )
    for _ in range(thresholds.apogee_confirmation_samples):
        machine.update(readings(altitude_m=1497.0, vertical_velocity_m_s=-2.0))
    assert machine.current_state is MissionState.APOGEE
    return machine


def test_starts_in_prelaunch_and_requires_consecutive_launch_samples() -> None:
    actions = FakeActions()
    thresholds = fast_thresholds(launch_confirmation_samples=3)
    machine = StateMachine(actions, thresholds)
    machine.update(readings(altitude_m=1000.0))
    launch_data = readings(
        altitude_m=1010.0,
        vertical_velocity_m_s=10.0,
        acceleration_m_s2=(0.0, 0.0, 20.0),
    )

    assert machine.current_state is MissionState.PRELAUNCH
    machine.update(launch_data)
    machine.update(readings(altitude_m=1010.0, vertical_velocity_m_s=0.0))
    assert machine.current_state is MissionState.PRELAUNCH
    machine.update(launch_data)
    machine.update(launch_data)
    assert machine.update(launch_data) is MissionState.LAUNCHED


def test_apogee_requires_descent_and_drop_from_peak() -> None:
    machine = launch_and_apogee(FakeActions(), fast_thresholds())

    assert machine.current_state is MissionState.APOGEE


def test_apogee_confirmation_resets_when_descent_condition_is_lost() -> None:
    thresholds = fast_thresholds(apogee_confirmation_samples=3)
    machine = StateMachine(FakeActions(), thresholds)
    machine.update(readings(altitude_m=1000.0))
    for _ in range(thresholds.launch_confirmation_samples):
        machine.update(
            readings(
                altitude_m=1010.0,
                vertical_velocity_m_s=10.0,
                acceleration_m_s2=(0.0, 0.0, 20.0),
            )
        )
    machine.update(
        readings(
            altitude_m=1500.0,
            vertical_velocity_m_s=20.0,
            acceleration_m_s2=(0.0, 0.0, 20.0),
        )
    )

    machine.update(readings(altitude_m=1497.0, vertical_velocity_m_s=-2.0))
    machine.update(readings(altitude_m=1497.0, vertical_velocity_m_s=0.0))
    assert machine.current_state is MissionState.LAUNCHED
    machine.update(readings(altitude_m=1497.0, vertical_velocity_m_s=-2.0))
    machine.update(readings(altitude_m=1497.0, vertical_velocity_m_s=-2.0))
    assert machine.current_state is MissionState.LAUNCHED
    machine.update(readings(altitude_m=1497.0, vertical_velocity_m_s=-2.0))

    assert machine.current_state is MissionState.APOGEE


def test_separation_actions_require_confirmation_and_run_once() -> None:
    actions = FakeActions()
    machine = launch_and_apogee(actions, fast_thresholds())

    machine.update(readings(altitude_m=1490.0, payload_separated=True))
    assert actions.events == []
    machine.update(readings(altitude_m=1489.0, payload_separated=True))
    machine.update(readings(altitude_m=1488.0, payload_separated=True))

    assert actions.events == ["deploy", "tracking"]


def test_unreef_margin_and_touchdown_enter_land_and_keep_gps_active() -> None:
    actions = FakeActions()
    thresholds = fast_thresholds()
    machine = launch_and_apogee(actions, thresholds)
    unreef_altitude_m = (1000 - thresholds.unreef_margin_ft) * 0.3048

    machine.update(readings(altitude_m=unreef_altitude_m - 1, vertical_velocity_m_s=-5))
    assert machine.current_state is MissionState.APOGEE
    assert "cut_reefing_line" not in actions.events
    machine.update(readings(altitude_m=unreef_altitude_m - 1, vertical_velocity_m_s=-5))
    assert machine.current_state is MissionState.UNREEF
    assert actions.events == ["cut_reefing_line"]

    for _ in range(
        thresholds.touchdown_confirmation_samples
        + thresholds.touchdown_stability_window_samples
    ):
        machine.update(
            readings(
                altitude_m=100.0,
                vertical_velocity_m_s=0.0,
                acceleration_m_s2=(0.0, 0.0, 9.81),
            )
        )

    assert machine.current_state is MissionState.LAND
    assert actions.events[-4:] == [
        "stop_gimbal",
        "save_footage",
        "disable_nonessential",
        "keep_gps_active",
    ]


def test_low_voltage_actions_are_confirmed_and_run_once() -> None:
    actions = FakeActions()
    thresholds = fast_thresholds(low_voltage_confirmation_samples=3)
    machine = StateMachine(actions, thresholds)
    machine.update(readings(altitude_m=1000.0, supply_voltage_v=7.4))

    machine.update(readings(altitude_m=1000.0, supply_voltage_v=5.5))
    machine.update(readings(altitude_m=1000.0, supply_voltage_v=5.5))
    assert actions.events == []
    machine.update(readings(altitude_m=1000.0, supply_voltage_v=5.5))
    machine.update(readings(altitude_m=1000.0, supply_voltage_v=5.5))

    assert machine.current_state is MissionState.PRELAUNCH
    assert actions.events == ["stop_gimbal", "save_footage", "disable_nonessential"]


def test_ema_reduces_a_single_launch_acceleration_spike() -> None:
    actions = FakeActions()
    machine = StateMachine(actions)
    machine.update(readings(altitude_m=1000.0))

    machine.update(
        readings(
            altitude_m=1010.0,
            vertical_velocity_m_s=10.0,
            acceleration_m_s2=(0.0, 0.0, 40.0),
        )
    )

    assert machine.current_state is MissionState.PRELAUNCH
    assert actions.events == []


@pytest.mark.parametrize(
    "kwargs",
    [
        {"ema_alpha": 0.0},
        {"unreef_margin_ft": 1000.0},
        {"launch_confirmation_samples": 0},
        {"touchdown_acceleration_min_m_s2": 12.0},
    ],
)
def test_rejects_invalid_threshold_configuration(kwargs: dict[str, object]) -> None:
    with pytest.raises(ValueError):
        StateMachineThresholds(**kwargs)  # type: ignore[arg-type]


def test_rejects_malformed_sensor_data() -> None:
    with pytest.raises(ValueError, match="three axes"):
        SensorData(
            altitude_m=1000.0,
            vertical_velocity_m_s=0.0,
            acceleration_m_s2=(0.0, 9.81),
            supply_voltage_v=7.4,
        )
