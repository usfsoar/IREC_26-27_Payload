import math
import os

import pytest

from src.sensors import bno085


class FakeBNO08X:
    def __init__(self) -> None:
        self.acceleration = (1.0, 2.0, 3.0)
        self.gyro = (0.1, 0.2, 0.3)
        self.magnetic = (4.0, 5.0, 6.0)
        self.quaternion = (0.0, 0.0, 0.0, 1.0)
        self.enabled_features: list[tuple[int, int]] = []

    def enable_feature(self, feature_id: int, report_interval: int) -> None:
        self.enabled_features.append((feature_id, report_interval))


def create_fake_sensor(monkeypatch: pytest.MonkeyPatch) -> tuple[object, FakeBNO08X]:
    i2c = object()
    fake_sensor = FakeBNO08X()

    def create_driver(bus: object, address: int) -> FakeBNO08X:
        assert bus is i2c
        assert address == 0x4A
        return fake_sensor

    monkeypatch.setattr(bno085, "BNO08X_I2C", create_driver)
    return i2c, fake_sensor


@pytest.mark.parametrize(
    ("sample_rate_hz", "report_interval_us"),
    [(400, 2500), (1000, 1000)],
)
def test_configures_sensor_reports_at_requested_rate(
    monkeypatch: pytest.MonkeyPatch,
    sample_rate_hz: int,
    report_interval_us: int,
) -> None:
    i2c, fake_sensor = create_fake_sensor(monkeypatch)

    bno085.BNO085(i2c, sample_rate_hz=sample_rate_hz)

    assert fake_sensor.enabled_features == [
        (bno085.adafruit_bno08x.BNO_REPORT_ACCELEROMETER, report_interval_us),
        (bno085.adafruit_bno08x.BNO_REPORT_GYROSCOPE, report_interval_us),
        (bno085.adafruit_bno08x.BNO_REPORT_MAGNETOMETER, report_interval_us),
        (bno085.adafruit_bno08x.BNO_REPORT_ROTATION_VECTOR, report_interval_us),
    ]


def test_uses_supplied_i2c_and_address(monkeypatch: pytest.MonkeyPatch) -> None:
    i2c, _ = create_fake_sensor(monkeypatch)
    calls: list[tuple[object, int]] = []

    def create_driver(bus: object, address: int) -> FakeBNO08X:
        calls.append((bus, address))
        return FakeBNO08X()

    monkeypatch.setattr(bno085, "BNO08X_I2C", create_driver)

    bno085.BNO085(i2c)
    bno085.BNO085(i2c, address=0x4B)

    assert calls == [(i2c, 0x4A), (i2c, 0x4B)]


def test_read_returns_motion_values_and_orientation(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    i2c, fake_sensor = create_fake_sensor(monkeypatch)
    half_angle = math.pi / 4
    fake_sensor.quaternion = (0.0, 0.0, math.sin(half_angle), math.cos(half_angle))
    sensor = bno085.BNO085(i2c)

    reading = sensor.read()

    assert reading.acceleration_m_s2 == (1.0, 2.0, 3.0)
    assert reading.angular_velocity_rad_s == (0.1, 0.2, 0.3)
    assert reading.magnetic_field_uT == (4.0, 5.0, 6.0)
    assert reading.orientation_quaternion == fake_sensor.quaternion
    assert reading.heading_deg == pytest.approx(90.0)
    assert reading.roll_deg == pytest.approx(0.0)
    assert reading.pitch_deg == pytest.approx(0.0)


@pytest.mark.parametrize("sample_rate_hz", [399, 1001, 0, -1, 400.0, True])
def test_rejects_sample_rate_outside_supported_range(
    monkeypatch: pytest.MonkeyPatch,
    sample_rate_hz: int | float,
) -> None:
    i2c, _ = create_fake_sensor(monkeypatch)

    with pytest.raises(ValueError, match="sample_rate_hz"):
        bno085.BNO085(i2c, sample_rate_hz=sample_rate_hz)


def test_rejects_zero_length_quaternion(monkeypatch: pytest.MonkeyPatch) -> None:
    i2c, fake_sensor = create_fake_sensor(monkeypatch)
    fake_sensor.quaternion = (0.0, 0.0, 0.0, 0.0)
    sensor = bno085.BNO085(i2c)

    with pytest.raises(RuntimeError, match="zero-length"):
        sensor.read()


@pytest.mark.hardware
def test_bno085_hardware_smoke() -> None:
    if os.environ.get("RUN_HARDWARE_TESTS") != "1":
        pytest.skip("Set RUN_HARDWARE_TESTS=1 to run the connected-hardware test")

    import board

    sensor = bno085.BNO085(board.I2C())
    reading = sensor.read()
    values = (
        *reading.acceleration_m_s2,
        *reading.angular_velocity_rad_s,
        *reading.magnetic_field_uT,
        *reading.orientation_quaternion,
        reading.heading_deg,
        reading.roll_deg,
        reading.pitch_deg,
    )
    assert all(math.isfinite(value) for value in values)
