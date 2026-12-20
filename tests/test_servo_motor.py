import sys
from types import ModuleType

import pytest

from src.motor_control import servo


class FakeAngularServo:
    def __init__(
        self,
        pin: int,
        *,
        min_angle: float,
        max_angle: float,
        pin_factory: object,
    ) -> None:
        self.pin = pin
        self.min_angle = min_angle
        self.max_angle = max_angle
        self.pin_factory = pin_factory
        self.angle: float | None = None


def install_fake_gpiozero(
    monkeypatch: pytest.MonkeyPatch,
) -> tuple[list[FakeAngularServo], list[object]]:
    servos: list[FakeAngularServo] = []
    factories: list[object] = []

    def create_servo(
        pin: int,
        *,
        min_angle: float,
        max_angle: float,
        pin_factory: object,
    ) -> FakeAngularServo:
        instance = FakeAngularServo(
            pin,
            min_angle=min_angle,
            max_angle=max_angle,
            pin_factory=pin_factory,
        )
        servos.append(instance)
        return instance

    def create_factory() -> object:
        instance = object()
        factories.append(instance)
        return instance

    gpiozero_module = ModuleType("gpiozero")
    gpiozero_module.AngularServo = create_servo
    pins_module = ModuleType("gpiozero.pins")
    pins_module.__path__ = []
    lgpio_module = ModuleType("gpiozero.pins.lgpio")
    lgpio_module.LGPIOFactory = create_factory
    monkeypatch.setitem(sys.modules, "gpiozero", gpiozero_module)
    monkeypatch.setitem(sys.modules, "gpiozero.pins", pins_module)
    monkeypatch.setitem(sys.modules, "gpiozero.pins.lgpio", lgpio_module)
    return servos, factories


def test_initializes_servo_with_pin_angle_limits_and_lgpio_factory(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    servos, factories = install_fake_gpiozero(monkeypatch)

    servo_motor = servo.ServoMotor(18, min_angle=0, max_angle=180)

    assert len(servos) == 1
    assert servos[0].pin == 18
    assert servos[0].min_angle == 0
    assert servos[0].max_angle == 180
    assert servos[0].pin_factory is factories[0]
    assert servo_motor._servo is servos[0]


def test_set_angle_sends_requested_angle_to_servo(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    servos, _ = install_fake_gpiozero(monkeypatch)
    servo_motor = servo.ServoMotor(18)

    servo_motor.set_angle(37.5)

    assert servos[0].angle == 37.5


def test_uses_gpiozero_default_angle_limits(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    servos, _ = install_fake_gpiozero(monkeypatch)

    servo.ServoMotor(18)

    assert servos[0].min_angle == -90
    assert servos[0].max_angle == 90
