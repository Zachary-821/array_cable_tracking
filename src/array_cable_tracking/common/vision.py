"""视觉公共能力，封装 OpenCV 依赖与摄像头打开逻辑。"""

from __future__ import annotations

import sys
from typing import Any

try:
    import cv2  # type: ignore[import-not-found]
except Exception:
    cv2 = None

try:
    import numpy as np  # type: ignore[import-not-found]
except Exception:
    np = None


def open_camera(camera_index: int, *, width: int | None, height: int | None) -> Any:
    if cv2 is None:
        raise RuntimeError("OpenCV 不可用，请先安装 opencv-python")

    backend_candidates: list[int | None] = []
    if sys.platform.startswith("win"):
        backend_candidates.extend(_resolve_backends("CAP_DSHOW", "CAP_MSMF"))
    elif sys.platform.startswith("linux"):
        backend_candidates.extend(_resolve_backends("CAP_V4L2"))
    elif sys.platform == "darwin":
        backend_candidates.extend(_resolve_backends("CAP_AVFOUNDATION"))
    backend_candidates.append(None)

    for backend in backend_candidates:
        capture = cv2.VideoCapture(camera_index) if backend is None else cv2.VideoCapture(camera_index, backend)
        if width:
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        if height:
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        if capture.isOpened():
            return capture
        capture.release()
    raise RuntimeError(f"无法打开本机摄像头: index={camera_index}, platform={sys.platform}")


def _resolve_backends(*names: str) -> list[int]:
    values: list[int] = []
    for name in names:
        backend = getattr(cv2, name, None)
        if isinstance(backend, int):
            values.append(backend)
    return values
