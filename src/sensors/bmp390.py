"""Interface for the Adafruit BMP390 barometric pressure sensor."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import TYPE_CHECKING, Protocol

import adafruit_bmp3xx

if TYPE_CHECKING:
    from busio import I2C


@dataclass(frozen=True)
class BMP390Reading:
    """Values gathered by BMP390.read(), with units in the field names."""

    pressure_hpa: float
    temperature_c: float
    altitude_m: float


class _BMP3XX(Protocol):
    @property
    def pressure(self) -> float: ...

    @property
    def temperature(self) -> float: ...


class BMP390:
    """Read pressure and temperature from a BMP390 on a supplied I2C bus."""

    def __init__(
        self,
        i2c: I2C,
        address: int = 0x77,
        sea_level_pressure_hpa: float = 1013.25,
    ) -> None:
        if not math.isfinite(sea_level_pressure_hpa) or sea_level_pressure_hpa <= 0:
            raise ValueError("sea_level_pressure_hpa must be a positive finite value")

        self._sea_level_pressure_hpa = sea_level_pressure_hpa
        self._sensor: _BMP3XX = adafruit_bmp3xx.BMP3XX_I2C(i2c, address=address)

    def read(self) -> BMP390Reading:
        """Return pressure, temperature, and estimated altitude.

        The Adafruit driver triggers separate conversions for pressure and temperature.
        """
        pressure_hpa = self._sensor.pressure
        temperature_c = self._sensor.temperature
        altitude_m = 44307.7 * (
            1 - (pressure_hpa / self._sea_level_pressure_hpa) ** 0.190284
        )
        return BMP390Reading(
            pressure_hpa=pressure_hpa,
            temperature_c=temperature_c,
            altitude_m=altitude_m,
        )
