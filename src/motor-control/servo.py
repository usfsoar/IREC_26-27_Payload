"""Angle-based PWM control for a servo connected to a Raspberry Pi 5."""

from __future__ import annotations


class ServoMotor:
    """Control a servo using GPIO Zero's Raspberry Pi 5-compatible PWM backend.

    The pin number uses BCM numbering. Angles default to -90° through 90°;
    pass servo-specific limits when constructing the controller.
    """

    def __init__(
        self,
        pin: int,
        min_angle: float = -90,
        max_angle: float = 90,
    ) -> None:
        try:
            from gpiozero import AngularServo  # pyright: ignore[reportMissingImports]
            from gpiozero.pins.lgpio import LGPIOFactory  # pyright: ignore[reportMissingImports]
        except ImportError as exc:
            raise RuntimeError(
                "ServoMotor requires GPIO Zero and lgpio; on Raspberry Pi OS install "
                "'sudo apt install python3-gpiozero python3-lgpio'"
            ) from exc

        self._servo = AngularServo(
            pin,
            min_angle=min_angle,
            max_angle=max_angle,
            pin_factory=LGPIOFactory(),
        )

    def set_angle(self, angle: float) -> None:
        """Set the servo to an angle within its configured limits."""
        self._servo.angle = angle
