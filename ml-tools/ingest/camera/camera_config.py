"""USB camera defaults and a place to record measured calibration."""

from dataclasses import dataclass


CAMERA_INDEX = 0
OUTPUT_WIDTH = 640
OUTPUT_HEIGHT = 360
OUTPUT_FPS = 15
JPEG_QUALITY = 80
HORIZONTAL_FOV_DEG = 70.4


@dataclass(frozen=True)
class CameraIntrinsics:
    """Calibration at the capture resolution, before any resize or crop."""

    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    distortion: tuple[float, ...]


CALIBRATED_INTRINSICS: CameraIntrinsics | None = None
