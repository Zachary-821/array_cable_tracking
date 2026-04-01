"""感知处理器实现，包含声呐与相机识别流程。"""

from __future__ import annotations

import json
import logging
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from array_cable_tracking.common import cv2, np
from array_cable_tracking.config.models import CameraOpenCvConfig, SonarOpenCvConfig

@dataclass(slots=True)
class ProcessedOutputs:
    image_payload: bytes
    detect_payload: bytes
    detected: bool
    backend: str


class _BaseProcessor:
    _yolo_class: Any | None = None

    def __init__(self, *, name: str, yolo_model_path: str | None = None, backend_mode: str = "both") -> None:
        self._name = name
        self._logger = logging.getLogger(self.__class__.__name__)
        self._yolo_model_path = yolo_model_path
        self._yolo_model: Any | None = None
        self._backend_mode = backend_mode if backend_mode in {"opencv", "yolo", "both"} else "both"

    def process(self, payload: bytes) -> ProcessedOutputs:
        image = self._decode_image(payload)
        if image is None:
            return self._build_failure(payload=payload, backend="decode")
        if self._backend_mode in {"opencv", "both"}:
            opencv = self._detect_with_opencv(image)
            if opencv is not None:
                detect_payload = self._build_detect_payload(opencv)
                image_payload = self._encode_image(opencv["annotated"], fallback=payload)
                return ProcessedOutputs(
                    image_payload=image_payload,
                    detect_payload=detect_payload,
                    detected=True,
                    backend="opencv",
                )
        if self._backend_mode in {"yolo", "both"}:
            yolo = self._detect_with_yolo(image)
            if yolo is not None:
                detect_payload = self._build_detect_payload(yolo)
                image_payload = self._encode_image(yolo["annotated"], fallback=payload)
                return ProcessedOutputs(
                    image_payload=image_payload,
                    detect_payload=detect_payload,
                    detected=True,
                    backend="yolo",
                )
        return self._build_failure(payload=self._encode_image(image, fallback=payload), backend="none")

    def _decode_image(self, payload: bytes) -> Any | None:
        if cv2 is None or np is None:
            self._logger.warning("%s: OpenCV 或 NumPy 不可用，无法解码图像", self._name)
            return None
        buffer = np.frombuffer(payload, dtype=np.uint8)
        return cv2.imdecode(buffer, cv2.IMREAD_COLOR)

    def _encode_image(self, image: Any, *, fallback: bytes) -> bytes:
        if cv2 is None:
            return fallback
        ok, encoded = cv2.imencode(".jpg", image)
        if not ok:
            return fallback
        return encoded.tobytes()

    def _build_failure(self, *, payload: bytes, backend: str) -> ProcessedOutputs:
        detect_payload = self._build_detect_payload(self._empty_detection_result())
        return ProcessedOutputs(
            image_payload=payload,
            detect_payload=detect_payload,
            detected=False,
            backend=backend,
        )

    def _detect_with_yolo(self, image: Any) -> dict[str, Any] | None:
        yolo_class = self._resolve_yolo_class()
        if yolo_class is None or cv2 is None:
            return None
        model = self._load_yolo_model()
        if model is None:
            return None
        try:
            predictions = model.predict(image, verbose=False)
        except Exception:
            self._logger.exception("%s: YOLO 推理失败", self._name)
            return None
        if not predictions:
            return None
        result = predictions[0]
        boxes = getattr(result, "boxes", None)
        if boxes is None or len(boxes) == 0:
            return None
        confs = boxes.conf.tolist()
        best_index = max(range(len(confs)), key=confs.__getitem__)
        x1, y1, x2, y2 = [int(v) for v in boxes.xyxy[best_index].tolist()]
        center_x = int((x1 + x2) / 2)
        center_y = int((y1 + y2) / 2)
        annotated = image.copy()
        cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 0, 255), 2)
        cv2.circle(annotated, (center_x, center_y), 4, (0, 0, 255), -1)
        return self._yolo_to_detection(
            x1=x1,
            y1=y1,
            x2=x2,
            y2=y2,
            center_x=center_x,
            center_y=center_y,
            confidence=float(confs[best_index]),
            annotated=annotated,
        )

    def _load_yolo_model(self) -> Any | None:
        if self._yolo_model is not None:
            return self._yolo_model
        yolo_class = self._resolve_yolo_class()
        if yolo_class is None:
            return None
        model_path = self._yolo_model_path
        if model_path:
            resolved = Path(model_path)
            if not resolved.exists():
                self._logger.warning("%s: YOLO 模型不存在: %s", self._name, resolved)
                return None
        try:
            self._yolo_model = yolo_class(model_path or "yolov8n.pt")
        except Exception:
            self._logger.exception("%s: YOLO 模型加载失败", self._name)
            return None
        return self._yolo_model

    @classmethod
    def _resolve_yolo_class(cls) -> Any | None:
        if cls._yolo_class is not None:
            return cls._yolo_class
        try:
            from ultralytics import YOLO as yolo_class  # type: ignore[import-not-found]
        except Exception:
            return None
        cls._yolo_class = yolo_class
        return cls._yolo_class

    def _build_detect_payload(self, result: dict[str, Any]) -> bytes:
        payload = {key: value for key, value in result.items() if key != "annotated"}
        return json.dumps(payload, ensure_ascii=False).encode("utf-8")

    def _empty_detection_result(self) -> dict[str, Any]:
        raise NotImplementedError

    def _detect_with_opencv(self, image: Any) -> dict[str, Any] | None:
        raise NotImplementedError

    def _yolo_to_detection(self, **kwargs: Any) -> dict[str, Any]:
        raise NotImplementedError


class SonarProcessor(_BaseProcessor):
    def __init__(
        self,
        *,
        opencv: SonarOpenCvConfig,
        yolo_model_path: str | None = None,
        backend_mode: str = "both",
    ) -> None:
        super().__init__(name="sonar", yolo_model_path=yolo_model_path, backend_mode=backend_mode)
        self._opencv = opencv

    def _empty_detection_result(self) -> dict[str, Any]:
        return {"classL": 0, "xL": 0.0, "yL": 0.0}

    def _detect_with_opencv(self, image: Any) -> dict[str, Any] | None:
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        kernel = self._opencv.gaussian_kernel_size
        blurred = cv2.GaussianBlur(gray, (kernel, kernel), 0)
        edges = cv2.Canny(
            blurred,
            self._opencv.canny_threshold1,
            self._opencv.canny_threshold2,
        )
        lines = cv2.HoughLinesP(
            edges,
            1,
            np.pi / 180,
            threshold=self._opencv.hough_threshold,
            minLineLength=self._opencv.hough_min_line_length,
            maxLineGap=self._opencv.hough_max_line_gap,
        )
        if lines is None or len(lines) == 0:
            return None
        longest = max(lines, key=lambda line: _line_length(line[0]))
        x1, y1, x2, y2 = [int(v) for v in longest[0]]
        center_x = int((x1 + x2) / 2)
        center_y = int((y1 + y2) / 2)
        annotated = image.copy()
        cv2.line(annotated, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.circle(annotated, (center_x, center_y), 4, (0, 255, 0), -1)
        return {
            "classL": 1,
            "xL": float(center_x),
            "yL": float(center_y),
            "backend": "opencv",
            "annotated": annotated,
        }

    def _yolo_to_detection(self, **kwargs: Any) -> dict[str, Any]:
        return {
            "classL": 1,
            "xL": float(kwargs["center_x"]),
            "yL": float(kwargs["center_y"]),
            "backend": "yolo",
            "confidence": kwargs["confidence"],
            "annotated": kwargs["annotated"],
        }


class CameraProcessor(_BaseProcessor):
    def __init__(
        self,
        *,
        opencv: CameraOpenCvConfig,
        yolo_model_path: str | None = None,
        backend_mode: str = "both",
    ) -> None:
        super().__init__(name="camera", yolo_model_path=yolo_model_path, backend_mode=backend_mode)
        self._opencv = opencv

    def _empty_detection_result(self) -> dict[str, Any]:
        return {"classL": 0, "xL": 0.0, "yL": 0.0, "zL": 0.0, "phiL": 0.0, "thetaL": 0.0, "psiL": 0.0}

    def _detect_with_opencv(self, image: Any) -> dict[str, Any] | None:
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        kernel = self._opencv.gaussian_kernel_size
        blurred = cv2.GaussianBlur(gray, (kernel, kernel), 0)
        edges = cv2.Canny(
            blurred,
            self._opencv.canny_threshold1,
            self._opencv.canny_threshold2,
        )
        contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None
        candidate = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(candidate)
        height, width = gray.shape
        if area < (width * height * self._opencv.min_area_ratio):
            return None
        rect = cv2.minAreaRect(candidate)
        (center_x, center_y), (w, h), angle = rect
        major = max(w, h)
        minor = min(w, h)
        if minor <= 1 or (major / minor) < self._opencv.min_aspect_ratio:
            return None
        box = cv2.boxPoints(rect).astype(int)
        annotated = image.copy()
        cv2.drawContours(annotated, [box], 0, (255, 0, 0), 2)
        cv2.circle(annotated, (int(center_x), int(center_y)), 4, (255, 0, 0), -1)
        z_l = float(max(0.1, min(10.0, 1000.0 / (major + 1.0))))
        psi_l = float(angle)
        return {
            "classL": 1,
            "xL": float(center_x),
            "yL": float(center_y),
            "zL": z_l,
            "phiL": 0.0,
            "thetaL": 0.0,
            "psiL": psi_l,
            "backend": "opencv",
            "annotated": annotated,
        }

    def _yolo_to_detection(self, **kwargs: Any) -> dict[str, Any]:
        width = max(1, kwargs["x2"] - kwargs["x1"])
        height = max(1, kwargs["y2"] - kwargs["y1"])
        major = max(width, height)
        z_l = float(max(0.1, min(10.0, 1000.0 / (major + 1.0))))
        return {
            "classL": 1,
            "xL": float(kwargs["center_x"]),
            "yL": float(kwargs["center_y"]),
            "zL": z_l,
            "phiL": 0.0,
            "thetaL": 0.0,
            "psiL": 0.0,
            "backend": "yolo",
            "confidence": kwargs["confidence"],
            "annotated": kwargs["annotated"],
        }


def _line_length(line: Any) -> float:
    x1, y1, x2, y2 = line
    return float(((x2 - x1) ** 2 + (y2 - y1) ** 2) ** 0.5)
