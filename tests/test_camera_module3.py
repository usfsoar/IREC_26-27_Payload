import os
import time
from pathlib import Path

import pytest

from src.sensors import camera_module3


class FakeFrame:
    shape = (540, 960, 3)


class FakeCamera:
    def __init__(self) -> None:
        self.events: list[tuple[object, ...]] = []
        self.frame = FakeFrame()

    def create_video_configuration(
        self,
        *,
        main: dict[str, object],
        lores: dict[str, object],
        buffer_count: int,
    ) -> str:
        self.events.append(("configure_streams", main, lores, buffer_count))
        return "configuration"

    def configure(self, configuration: object) -> None:
        self.events.append(("configure", configuration))

    def start(self) -> None:
        self.events.append(("start",))

    def stop(self) -> None:
        self.events.append(("stop",))

    def close(self) -> None:
        self.events.append(("close",))

    def capture_array(self, name: str) -> FakeFrame:
        self.events.append(("capture_array", name))
        return self.frame

    def capture_file(self, output: str) -> None:
        self.events.append(("capture_file", output))

    def start_recording(self, encoder: object, output: str) -> None:
        self.events.append(("start_recording", encoder, output))

    def stop_recording(self) -> None:
        self.events.append(("stop_recording",))


def create_camera(
    monkeypatch: pytest.MonkeyPatch,
) -> tuple[camera_module3.CameraModule3, FakeCamera]:
    fake = FakeCamera()
    monkeypatch.setattr(camera_module3, "_create_camera", lambda: fake)
    return camera_module3.CameraModule3(), fake


def test_configures_video_and_vision_streams(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    camera, fake = create_camera(monkeypatch)

    assert fake.events == [
        (
            "configure_streams",
            {"size": (1920, 1080), "format": "YUV420"},
            {"size": (960, 540), "format": "RGB888"},
            4,
        ),
        ("configure", "configuration"),
        ("start",),
    ]

    camera.close()


def test_capture_frame_returns_low_resolution_stream(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    camera, fake = create_camera(monkeypatch)

    frame = camera.capture_frame()

    assert frame is fake.frame
    assert fake.events[-1] == ("capture_array", "lores")
    camera.close()


def test_rejects_frame_with_unexpected_dimensions(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    camera, fake = create_camera(monkeypatch)
    fake.frame = type("WrongSizeFrame", (), {"shape": (480, 640, 3)})()

    with pytest.raises(RuntimeError, match="expected \\(540, 960, 3\\)"):
        camera.capture_frame()
    camera.close()


def test_capture_photo_saves_to_requested_path(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    camera, fake = create_camera(monkeypatch)
    photo_path = tmp_path / "test.jpg"

    camera.capture_photo(photo_path)

    assert fake.events[-1] == ("capture_file", str(photo_path))
    camera.close()


def test_start_and_stop_recording_use_h264_encoder(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    camera, fake = create_camera(monkeypatch)
    encoder = object()
    monkeypatch.setattr(camera_module3, "_create_h264_encoder", lambda: encoder)
    video_path = tmp_path / "flight.h264"

    camera.start_recording(video_path)
    camera.stop_recording()

    assert fake.events[-2] == ("start_recording", encoder, str(video_path))
    assert fake.events[-1] == ("stop_recording",)
    camera.close()


@pytest.mark.parametrize(
    ("name", "operation", "suffix"),
    [
        ("photo", "photo", ".png"),
        ("video", "video", ".mp4"),
    ],
)
def test_rejects_unsupported_output_extension(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    name: str,
    operation: str,
    suffix: str,
) -> None:
    camera, _ = create_camera(monkeypatch)
    output_path = tmp_path / f"{name}{suffix}"

    with pytest.raises(ValueError, match="extensions"):
        if operation == "photo":
            camera.capture_photo(output_path)
        else:
            camera.start_recording(output_path)
    camera.close()


def test_close_stops_active_recording_and_rejects_future_capture(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    camera, fake = create_camera(monkeypatch)
    monkeypatch.setattr(camera_module3, "_create_h264_encoder", object)
    camera.start_recording(tmp_path / "flight.h264")

    camera.close()
    camera.close()

    assert fake.events[-3:] == [
        ("stop_recording",),
        ("stop",),
        ("close",),
    ]
    with pytest.raises(RuntimeError, match="closed"):
        camera.capture_frame()


@pytest.mark.hardware
def test_camera_module3_hardware_capture_and_recording(tmp_path: Path) -> None:
    if os.environ.get("RUN_CAMERA_HARDWARE_TESTS") != "1":
        pytest.skip(
            "Set RUN_CAMERA_HARDWARE_TESTS=1 to run the connected-camera test"
        )

    camera = camera_module3.CameraModule3()
    try:
        frame = camera.capture_frame()
        photo_path = tmp_path / "camera-module3.jpg"
        video_path = tmp_path / "camera-module3.h264"
        camera.capture_photo(photo_path)
        camera.start_recording(video_path)
        time.sleep(1)
        camera.stop_recording()
    finally:
        camera.close()

    assert frame.shape == (540, 960, 3)
    assert photo_path.is_file() and photo_path.stat().st_size > 0
    assert video_path.is_file() and video_path.stat().st_size > 0
