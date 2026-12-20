"""Interface for the Raspberry Pi Camera Module 3."""

from __future__ import annotations

from pathlib import Path
from threading import Lock
from typing import TYPE_CHECKING, Protocol

if TYPE_CHECKING:
    import numpy as np
    from numpy.typing import NDArray


class _Picamera2(Protocol):
    def create_video_configuration(
        self,
        *,
        main: dict[str, object],
        lores: dict[str, object],
        buffer_count: int,
    ) -> object: ...

    def configure(self, configuration: object) -> None: ...

    def start(self) -> None: ...

    def stop(self) -> None: ...

    def close(self) -> None: ...

    def capture_array(self, name: str) -> NDArray[np.uint8]: ...

    def capture_file(self, output: str) -> None: ...

    def start_recording(self, encoder: object, output: str) -> None: ...

    def stop_recording(self) -> None: ...


def _create_camera() -> _Picamera2:
    try:
        from picamera2 import Picamera2  # pyright: ignore[reportMissingImports]
    except ImportError as exc:
        raise RuntimeError(
            "Picamera2 is required; install it on Raspberry Pi OS with "
            "'sudo apt install python3-picamera2'"
        ) from exc
    return Picamera2()


def _create_h264_encoder() -> object:
    try:
        from picamera2.encoders import H264Encoder  # pyright: ignore[reportMissingImports]
    except ImportError as exc:
        raise RuntimeError(
            "Picamera2's H264Encoder is required to record video"
        ) from exc
    return H264Encoder()


class CameraModule3:
    """Capture vision frames and record 1080p video to a caller-selected path.

    Start recording when payload separation occurs and stop at touchdown. Select
    a video path on the onboard microSD card to keep flight footage on the payload.
    """

    VIDEO_SIZE = (1920, 1080)
    VISION_SIZE = (960, 540)

    def __init__(self) -> None:
        self._lock = Lock()
        self._camera = _create_camera()
        self._recording = False
        self._closed = False
        configuration = self._camera.create_video_configuration(
            main={"size": self.VIDEO_SIZE, "format": "YUV420"},
            lores={"size": self.VISION_SIZE, "format": "RGB888"},
            buffer_count=4,
        )
        self._camera.configure(configuration)
        self._camera.start()

    def capture_frame(self) -> NDArray[np.uint8]:
        """Return one RGB frame at the 960×540 vision resolution."""
        with self._lock:
            self._ensure_open()
            frame = self._camera.capture_array("lores")
        expected_shape = (self.VISION_SIZE[1], self.VISION_SIZE[0], 3)
        if frame.shape != expected_shape:
            raise RuntimeError(
                f"Camera returned frame shape {frame.shape}; expected {expected_shape}"
            )
        return frame

    def capture_photo(self, output_path: str | Path) -> None:
        """Save a JPEG photo using the configured 1920×1080 main stream."""
        path = self._validated_path(output_path, {".jpg", ".jpeg"})
        with self._lock:
            self._ensure_open()
            self._camera.capture_file(str(path))

    def start_recording(self, output_path: str | Path) -> None:
        """Begin recording an H.264 video to a new .h264 file."""
        with self._lock:
            self._ensure_open()
            if self._recording:
                raise RuntimeError("Camera is already recording")
            path = self._validated_path(output_path, {".h264"})
            self._camera.start_recording(_create_h264_encoder(), str(path))
            self._recording = True

    def stop_recording(self) -> None:
        """Stop the active video recording and finish writing its file."""
        with self._lock:
            self._ensure_open()
            if not self._recording:
                raise RuntimeError("Camera is not recording")
            self._camera.stop_recording()
            self._recording = False

    def close(self) -> None:
        """Stop camera activity and release the camera device."""
        with self._lock:
            if self._closed:
                return
            if self._recording:
                self._camera.stop_recording()
                self._recording = False
            self._camera.stop()
            self._camera.close()
            self._closed = True

    def _ensure_open(self) -> None:
        if self._closed:
            raise RuntimeError("Camera is closed")

    @staticmethod
    def _validated_path(
        output_path: str | Path,
        allowed_suffixes: set[str],
    ) -> Path:
        path = Path(output_path)
        if path.suffix.lower() not in allowed_suffixes:
            suffixes = ", ".join(sorted(allowed_suffixes))
            raise ValueError(f"Output path must use one of these extensions: {suffixes}")
        if not path.parent.is_dir():
            raise FileNotFoundError(f"Output directory does not exist: {path.parent}")
        if path.exists():
            raise FileExistsError(f"Output file already exists: {path}")
        return path
