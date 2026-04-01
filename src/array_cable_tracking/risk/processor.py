"""碰撞风险评估与预警结果生成处理器。"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Any

from array_cable_tracking.common import cv2, np
from array_cable_tracking.config.models import RiskProcessorConfig


@dataclass(slots=True)
class CollisionWarningOutputs:
    warning_payload: bytes
    detect_payload: bytes
    image_payload: bytes


class CollisionWarningProcessor:
    def __init__(self, *, config: RiskProcessorConfig | None = None) -> None:
        self._config = config or RiskProcessorConfig(
            enabled=True,
            critical_distance_m=1.5,
            high_distance_m=3.0,
            medium_distance_m=5.0,
            critical_ttc_sec=2.5,
            high_ttc_sec=5.0,
            medium_ttc_sec=8.0,
            yaw_raise_threshold_deg=25.0,
            yaw_raise_distance_m=5.0,
            posture_raise_threshold_deg=45.0,
        )
        self._last_pose = {"phiL": 0.0, "thetaL": 0.0, "psiL": 0.0}
        self._last_image_payload = b""

    def evaluate(
        self,
        *,
        tracking_payload: bytes,
        camera_detect_payload: bytes | None,
        image_payload: bytes | None,
        received_at: datetime,
    ) -> CollisionWarningOutputs:
        tracking = self._loads_payload(tracking_payload)
        if camera_detect_payload:
            self._last_pose = self._extract_pose(self._loads_payload(camera_detect_payload))
        if image_payload:
            self._last_image_payload = image_payload
        risk = self._assess_risk(tracking)
        warning_payload = self._build_warning_payload(risk, received_at)
        detect_payload = self._build_detect_payload(risk, received_at)
        image = self._build_warning_image(risk)
        return CollisionWarningOutputs(
            warning_payload=json.dumps(warning_payload, ensure_ascii=False).encode("utf-8"),
            detect_payload=json.dumps(detect_payload, ensure_ascii=False).encode("utf-8"),
            image_payload=image,
        )

    def _assess_risk(self, tracking: dict[str, Any]) -> dict[str, Any]:
        if not self._config.enabled:
            return {
                "detected": False,
                "level": "none",
                "level_score": 0,
                "distance_m": 0.0,
                "ttc_sec": None,
                "approach_speed_mps": 0.0,
                "relative_pose_deg": self._last_pose,
                "relative_position_m": {"xL": 0.0, "yL": 0.0, "zL": 0.0},
                "recommendation": "风险控制已禁用",
            }
        class_l = int(self._coerce_float(tracking.get("classL"), default=0.0) > 0.5)
        x = self._coerce_float(tracking.get("xL"), default=0.0)
        y = self._coerce_float(tracking.get("yL"), default=0.0)
        z = self._coerce_float(tracking.get("zL"), default=0.0)
        vx = self._coerce_float(tracking.get("vxL"), default=0.0)
        vy = self._coerce_float(tracking.get("vyL"), default=0.0)
        vz = self._coerce_float(tracking.get("vzL"), default=0.0)
        phi = self._last_pose["phiL"]
        theta = self._last_pose["thetaL"]
        psi = self._last_pose["psiL"]
        distance = math.sqrt(x * x + y * y + z * z)
        if class_l == 0:
            return {
                "detected": False,
                "level": "none",
                "level_score": 0,
                "distance_m": round(distance, 3),
                "ttc_sec": None,
                "approach_speed_mps": 0.0,
                "relative_pose_deg": {"phiL": phi, "thetaL": theta, "psiL": psi},
                "relative_position_m": {"xL": x, "yL": y, "zL": z},
                "recommendation": "保持监测",
            }
        approach_speed = max(0.0, -(x * vx + y * vy + z * vz) / max(distance, 1e-6))
        if approach_speed > 1e-6:
            ttc_sec = distance / approach_speed
        else:
            ttc_sec = math.inf
        bearing_deg = math.degrees(math.atan2(y, x)) if distance > 1e-6 else 0.0
        yaw_gap = abs(self._angle_diff_deg(psi, bearing_deg))
        posture_bias = abs(phi) * 0.2 + abs(theta) * 0.35 + abs(psi) * 0.45
        level = "low"
        if distance <= self._config.critical_distance_m or ttc_sec <= self._config.critical_ttc_sec:
            level = "critical"
        elif distance <= self._config.high_distance_m or ttc_sec <= self._config.high_ttc_sec:
            level = "high"
        elif distance <= self._config.medium_distance_m or ttc_sec <= self._config.medium_ttc_sec:
            level = "medium"
        if yaw_gap <= self._config.yaw_raise_threshold_deg and distance <= self._config.yaw_raise_distance_m:
            level = self._raise_level(level)
        if posture_bias >= self._config.posture_raise_threshold_deg and level in {"low", "medium"}:
            level = self._raise_level(level)
        level_score = {"none": 0, "low": 1, "medium": 2, "high": 3, "critical": 4}[level]
        recommendation = {
            "critical": "立即制动并执行应急避碰",
            "high": "降低速度并调整航向",
            "medium": "保持警戒并准备绕行",
            "low": "维持当前策略并持续跟踪",
        }[level]
        return {
            "detected": True,
            "level": level,
            "level_score": level_score,
            "distance_m": round(distance, 3),
            "ttc_sec": None if math.isinf(ttc_sec) else round(ttc_sec, 3),
            "approach_speed_mps": round(approach_speed, 3),
            "relative_pose_deg": {"phiL": round(phi, 3), "thetaL": round(theta, 3), "psiL": round(psi, 3)},
            "relative_position_m": {"xL": round(x, 3), "yL": round(y, 3), "zL": round(z, 3)},
            "bearing_deg": round(bearing_deg, 3),
            "yaw_gap_deg": round(yaw_gap, 3),
            "recommendation": recommendation,
        }

    def _build_warning_payload(self, risk: dict[str, Any], now: datetime) -> dict[str, Any]:
        return {
            "classL": 1 if risk["detected"] else 0,
            "risk_level": risk["level"],
            "risk_score": risk["level_score"],
            "distance_m": risk["distance_m"],
            "ttc_sec": risk["ttc_sec"],
            "approach_speed_mps": risk["approach_speed_mps"],
            "recommendation": risk["recommendation"],
            "timestamp": now.astimezone(timezone.utc).isoformat(),
        }

    def _build_detect_payload(self, risk: dict[str, Any], now: datetime) -> dict[str, Any]:
        return {
            "classL": 1 if risk["detected"] else 0,
            "risk_level": risk["level"],
            "risk_score": risk["level_score"],
            "relative_position_m": risk["relative_position_m"],
            "relative_pose_deg": risk["relative_pose_deg"],
            "bearing_deg": risk.get("bearing_deg", 0.0),
            "yaw_gap_deg": risk.get("yaw_gap_deg", 0.0),
            "distance_m": risk["distance_m"],
            "ttc_sec": risk["ttc_sec"],
            "timestamp": now.astimezone(timezone.utc).isoformat(),
        }

    def _build_warning_image(self, risk: dict[str, Any]) -> bytes:
        if cv2 is None or np is None:
            return self._last_image_payload
        base = self._decode_image(self._last_image_payload)
        if base is None:
            base = np.zeros((480, 640, 3), dtype=np.uint8)
        overlay = base.copy()
        color = self._risk_color(risk["level"])
        cv2.rectangle(overlay, (16, 16), (624, 176), color, 2)
        cv2.putText(overlay, f"RISK: {risk['level'].upper()}", (28, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.9, color, 2)
        cv2.putText(
            overlay,
            f"DIST: {risk['distance_m']} m   TTC: {risk['ttc_sec'] if risk['ttc_sec'] is not None else 'inf'} s",
            (28, 84),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (255, 255, 255),
            2,
        )
        pose = risk["relative_pose_deg"]
        cv2.putText(
            overlay,
            f"POSE phi/theta/psi: {pose['phiL']}/{pose['thetaL']}/{pose['psiL']} deg",
            (28, 116),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (255, 255, 255),
            2,
        )
        cv2.putText(overlay, risk["recommendation"], (28, 148), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
        ok, encoded = cv2.imencode(".jpg", overlay)
        if not ok:
            return self._last_image_payload
        return encoded.tobytes()

    def _decode_image(self, payload: bytes) -> Any | None:
        if not payload:
            return None
        buffer = np.frombuffer(payload, dtype=np.uint8)
        if buffer.size == 0:
            return None
        return cv2.imdecode(buffer, cv2.IMREAD_COLOR)

    def _risk_color(self, level: str) -> tuple[int, int, int]:
        if level == "critical":
            return (0, 0, 255)
        if level == "high":
            return (0, 140, 255)
        if level == "medium":
            return (0, 255, 255)
        if level == "low":
            return (0, 255, 0)
        return (255, 255, 255)

    def _loads_payload(self, payload: bytes) -> dict[str, Any]:
        try:
            data = json.loads(payload.decode("utf-8"))
        except Exception:
            return {}
        return data if isinstance(data, dict) else {}

    def _extract_pose(self, camera_detect: dict[str, Any]) -> dict[str, float]:
        return {
            "phiL": self._coerce_float(camera_detect.get("phiL"), default=0.0),
            "thetaL": self._coerce_float(camera_detect.get("thetaL"), default=0.0),
            "psiL": self._coerce_float(camera_detect.get("psiL"), default=0.0),
        }

    def _raise_level(self, level: str) -> str:
        mapping = {"low": "medium", "medium": "high", "high": "critical"}
        return mapping.get(level, level)

    def _angle_diff_deg(self, a: float, b: float) -> float:
        delta = (a - b + 180.0) % 360.0 - 180.0
        return delta

    def _coerce_float(self, value: Any, *, default: float) -> float:
        if isinstance(value, bool):
            return default
        try:
            result = float(value)
        except Exception:
            return default
        if not math.isfinite(result):
            return default
        return result
