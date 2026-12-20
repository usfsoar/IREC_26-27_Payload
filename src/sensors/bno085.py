"""Interface for the Adafruit BNO085 9-axis IMU."""

from __future__ import annotations

from dataclasses import dataclass
import math
from threading import Lock
from typing import TYPE_CHECKING, Protocol

import adafruit_bno08x
from adafruit_bno08x.i2c import BNO08X_I2C

if TYPE_CHECKING:
    from busio import I2C


@dataclass(frozen=True)
class BNO085Reading:
    """Values gathered by BNO085.read(), with units in the field names."""

    acceleration_m_s2: tuple[float, float, float]
    angular_velocity_rad_s: tuple[float, float, float]
    magnetic_field_uT: tuple[float, float, float]
    orientation_quaternion: tuple[float, float, float, float]
    heading_deg: float
    roll_deg: float
    pitch_deg: float


class _BNO08X(Protocol):
    @property
    def acceleration(self) -> tuple[float, float, float] | None: ...

    @property
    def gyro(self) -> tuple[float, float, float] | None: ...

    @property
    def magnetic(self) -> tuple[float, float, float] | None: ...

    @property
    def quaternion(self) -> tuple[float, float, float, float] | None: ...

    def enable_feature(self, feature_id: int, report_interval: int) -> None: ...


class BNO085:
    """Read 9-axis motion and orientation data from a BNO085 over I2C."""

    def __init__(
        self,
        i2c: I2C,
        address: int = 0x4A,
        sample_rate_hz: int = 400,
    ) -> None:
        if (
            isinstance(sample_rate_hz, bool)
            or not isinstance(sample_rate_hz, int)
            or not 400 <= sample_rate_hz <= 1000
        ):
            raise ValueError("sample_rate_hz must be an integer from 400 to 1000")

        self._lock = Lock()
        self._sensor: _BNO08X = BNO08X_I2C(i2c, address=address)
        report_interval_us = round(1_000_000 / sample_rate_hz)
        for feature in (
            adafruit_bno08x.BNO_REPORT_ACCELEROMETER,
            adafruit_bno08x.BNO_REPORT_GYROSCOPE,
            adafruit_bno08x.BNO_REPORT_MAGNETOMETER,
            adafruit_bno08x.BNO_REPORT_ROTATION_VECTOR,
        ):
            self._sensor.enable_feature(feature, report_interval_us)

    def read(self) -> BNO085Reading:
        """Return acceleration, angular velocity, magnetic field, and orientation."""
        with self._lock:
            acceleration = self._required_vector(self._sensor.acceleration, "acceleration")
            angular_velocity = self._required_vector(self._sensor.gyro, "gyroscope")
            magnetic_field = self._required_vector(self._sensor.magnetic, "magnetometer")
            quaternion = self._required_quaternion(self._sensor.quaternion)

        roll_deg, pitch_deg, heading_deg = self._euler_angles(quaternion)
        return BNO085Reading(
            acceleration_m_s2=acceleration,
            angular_velocity_rad_s=angular_velocity,
            magnetic_field_uT=magnetic_field,
            orientation_quaternion=quaternion,
            heading_deg=heading_deg,
            roll_deg=roll_deg,
            pitch_deg=pitch_deg,
        )

    @staticmethod
    def _required_vector(
        value: tuple[float, float, float] | None,
        name: str,
    ) -> tuple[float, float, float]:
        if value is None or len(value) != 3:
            raise RuntimeError(f"BNO085 {name} reading is unavailable or malformed")
        return value

    @staticmethod
    def _required_quaternion(
        value: tuple[float, float, float, float] | None,
    ) -> tuple[float, float, float, float]:
        if value is None or len(value) != 4:
            raise RuntimeError("BNO085 orientation reading is unavailable or malformed")
        return value

    @staticmethod
    def _euler_angles(
        quaternion: tuple[float, float, float, float],
    ) -> tuple[float, float, float]:
        x, y, z, w = quaternion
        norm = math.sqrt(x * x + y * y + z * z + w * w)
        if norm == 0:
            raise RuntimeError("BNO085 returned a zero-length orientation quaternion")
        x, y, z, w = (component / norm for component in quaternion)

        roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        sin_pitch = 2 * (w * y - z * x)
        pitch = (
            math.copysign(math.pi / 2, sin_pitch)
            if abs(sin_pitch) >= 1
            else math.asin(sin_pitch)
        )
        heading = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        return math.degrees(roll), math.degrees(pitch), math.degrees(heading) % 360
