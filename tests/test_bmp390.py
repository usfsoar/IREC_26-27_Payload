import math

import pytest

from src.sensors import bmp390


class FakeBMP3XX:
    def __init__(self, pressure: float, temperature: float) -> None:
        self.pressure = pressure
        self.temperature = temperature


def test_uses_supplied_i2c_bus_and_default_address(monkeypatch: pytest.MonkeyPatch) -> None:
    i2c = object()
    fake_sensor = FakeBMP3XX(1000.0, 20.0)
    calls: list[tuple[object, int]] = []

    def create_sensor(bus: object, address: int) -> FakeBMP3XX:
        calls.append((bus, address))
        return fake_sensor

    monkeypatch.setattr(bmp390.adafruit_bmp3xx, "BMP3XX_I2C", create_sensor)

    bmp390.BMP390(i2c)

    assert calls == [(i2c, 0x77)]


def test_read_returns_pressure_temperature_and_altitude(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    i2c = object()
    fake_sensor = FakeBMP3XX(900.0, 18.5)
    calls: list[tuple[object, int]] = []

    def create_sensor(bus: object, address: int) -> FakeBMP3XX:
        calls.append((bus, address))
        return fake_sensor

    monkeypatch.setattr(
        bmp390.adafruit_bmp3xx,
        "BMP3XX_I2C",
        create_sensor,
    )
    sensor = bmp390.BMP390(i2c, address=0x76, sea_level_pressure_hpa=1010.0)

    reading = sensor.read()

    assert calls == [(i2c, 0x76)]
    assert reading.pressure_hpa == 900.0
    assert reading.temperature_c == 18.5
    assert reading.altitude_m == pytest.approx(
        44307.7 * (1 - (900.0 / 1010.0) ** 0.190284)
    )


@pytest.mark.parametrize("pressure", [0.0, -1.0, math.inf, math.nan])
def test_rejects_invalid_sea_level_pressure(pressure: float) -> None:
    with pytest.raises(ValueError, match="sea_level_pressure_hpa"):
        bmp390.BMP390(object(), sea_level_pressure_hpa=pressure)
