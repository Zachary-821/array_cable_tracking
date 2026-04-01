"""多源观测融合与状态预测处理器。"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
from typing import Any

from array_cable_tracking.config.models import FusionProcessorConfig


@dataclass(slots=True)
class _Observation:
    source: str
    timestamp: datetime
    class_l: int
    x: float
    y: float
    z: float
    phi: float
    theta: float
    psi: float
    camera_center_offset_x: float
    camera_center_offset_y: float
    measurement_valid: bool
    time_valid: bool
    latency_sec: float
    quality: float


class TrackingFusionProcessor:
    def __init__(self, *, alignment_window_sec: float = 1.5, config: FusionProcessorConfig | None = None) -> None:
        self._config = config or FusionProcessorConfig(
            enable_prediction_fusion=True,
            alignment_window_sec=alignment_window_sec,
            clock_future_tolerance_sec=0.8,
            clock_stale_tolerance_sec=4.0,
            prediction_tracking_dt_cap_sec=1.8,
            prediction_search_dt_cap_sec=0.9,
            prediction_tracking_scale=0.82,
            prediction_search_scale=0.28,
            prediction_decay_after_steps=3,
            prediction_decay_factor=0.45,
            feedback_search_linear_scale=0.4,
        )
        self._alignment_window = timedelta(seconds=self._config.alignment_window_sec)
        self._observations: dict[str, _Observation] = {}
        self._state_x = 0.0
        self._state_y = 0.0
        self._state_z = 0.0
        self._state_vx = 0.0
        self._state_vy = 0.0
        self._state_vz = 0.0
        self._state_phi = 0.0
        self._state_theta = 0.0
        self._state_psi = 0.0
        self._camera_alignment_available = False
        self._camera_center_offset_x = 0.0
        self._camera_center_offset_y = 0.0
        self._prediction_steps_without_measurement = 0
        self._feedback_mode = "tracking"
        self._feedback_linear_scale = 1.0
        self._clock_future_tolerance_sec = self._config.clock_future_tolerance_sec
        self._clock_stale_tolerance_sec = self._config.clock_stale_tolerance_sec
        self._last_state_at: datetime | None = None

    def update(self, *, source: str, payload: bytes, received_at: datetime) -> bytes:
        data = self._loads_payload(payload)
        observation = self._to_observation(source=source, data=data, received_at=received_at)
        self._observations[source] = observation
        self._drop_stale(received_at)
        active = [item for item in self._observations.values() if item.class_l == 1]
        if not active:
            return self._emit_prediction_only(received_at, use_prediction=self._config.enable_prediction_fusion)
        self._prediction_steps_without_measurement = 0
        predicted = self._predict(received_at)
        if len(active) == 1:
            fused_x, fused_y, fused_z = self._single_source_fuse(predicted, active[0])
            source_mode = "single"
            sources = [active[0].source]
        else:
            fused_x, fused_y, fused_z = self._multi_source_fuse(active)
            source_mode = "multi"
            sources = sorted(item.source for item in active)
        fused_phi, fused_theta, fused_psi = self._fuse_pose(active)
        camera_alignment = self._extract_camera_alignment(active)
        self._update_state(
            fused_x=fused_x,
            fused_y=fused_y,
            fused_z=fused_z,
            fused_phi=fused_phi,
            fused_theta=fused_theta,
            fused_psi=fused_psi,
            camera_alignment=camera_alignment,
            now=received_at,
        )
        fusion_quality = self._compute_fusion_quality(active)
        latency_mean, latency_max = self._latency_stats()
        return self._encode_state(
            pre=0,
            class_l=1,
            source_mode=source_mode,
            sources=sources,
            fusion_quality=fusion_quality,
            tracking_valid=True,
            prediction_confidence=fusion_quality,
            latency_mean=latency_mean,
            latency_max=latency_max,
            now=received_at,
        )

    def _drop_stale(self, now: datetime) -> None:
        expired = []
        for key, item in self._observations.items():
            if now - item.timestamp > self._alignment_window:
                expired.append(key)
        for key in expired:
            self._observations.pop(key, None)

    def _single_source_fuse(self, predicted: tuple[float, float, float], obs: _Observation) -> tuple[float, float, float]:
        if self._last_state_at is None:
            return obs.x, obs.y, obs.z
        if not self._config.enable_prediction_fusion:
            return obs.x, obs.y, obs.z
        alpha = 0.82
        fused_x = alpha * obs.x + (1.0 - alpha) * predicted[0]
        fused_y = alpha * obs.y + (1.0 - alpha) * predicted[1]
        fused_z = alpha * obs.z + (1.0 - alpha) * predicted[2]
        return fused_x, fused_y, fused_z

    def _multi_source_fuse(self, observations: list[_Observation]) -> tuple[float, float, float]:
        weighted_x = 0.0
        weighted_y = 0.0
        weighted_z = 0.0
        weight_sum = 0.0
        for item in observations:
            weight = 1.0 / max(0.05, item.quality)
            weighted_x += item.x * weight
            weighted_y += item.y * weight
            weighted_z += item.z * weight
            weight_sum += weight
        if weight_sum <= 0.0:
            return self._state_x, self._state_y, self._state_z
        return weighted_x / weight_sum, weighted_y / weight_sum, weighted_z / weight_sum

    def _emit_prediction_only(self, now: datetime, *, use_prediction: bool) -> bytes:
        if use_prediction:
            px, py, pz = self._predict(now)
        else:
            px, py, pz = self._state_x, self._state_y, self._state_z
        self._state_x = px
        self._state_y = py
        self._state_z = pz
        self._camera_alignment_available = False
        self._camera_center_offset_x = 0.0
        self._camera_center_offset_y = 0.0
        if use_prediction:
            self._prediction_steps_without_measurement += 1
        else:
            self._prediction_steps_without_measurement = 0
        self._last_state_at = now
        prediction_confidence = (
            self._clamp(1.0 - 0.2 * self._prediction_steps_without_measurement, 0.0, 1.0) if use_prediction else 0.0
        )
        latency_mean, latency_max = self._latency_stats()
        return self._encode_state(
            pre=1,
            class_l=0,
            source_mode="prediction" if use_prediction else "prediction_disabled",
            sources=[],
            fusion_quality=0.0,
            tracking_valid=False,
            prediction_confidence=prediction_confidence,
            latency_mean=latency_mean,
            latency_max=latency_max,
            now=now,
        )

    def _predict(self, now: datetime) -> tuple[float, float, float]:
        if self._last_state_at is None:
            return self._state_x, self._state_y, self._state_z
        dt = max(0.0, (now - self._last_state_at).total_seconds())
        if self._feedback_mode == "search":
            dt = min(dt, self._config.prediction_search_dt_cap_sec)
            dynamic_scale = self._config.prediction_search_scale * self._feedback_linear_scale
        else:
            dt = min(dt, self._config.prediction_tracking_dt_cap_sec)
            dynamic_scale = self._config.prediction_tracking_scale * self._feedback_linear_scale
        if self._prediction_steps_without_measurement >= self._config.prediction_decay_after_steps:
            dynamic_scale *= self._config.prediction_decay_factor
        return (
            self._state_x + self._state_vx * dt * dynamic_scale,
            self._state_y + self._state_vy * dt * dynamic_scale,
            self._state_z + self._state_vz * dt * dynamic_scale,
        )

    def _update_state(
        self,
        *,
        fused_x: float,
        fused_y: float,
        fused_z: float,
        fused_phi: float,
        fused_theta: float,
        fused_psi: float,
        camera_alignment: tuple[bool, float, float],
        now: datetime,
    ) -> None:
        if self._last_state_at is not None:
            dt = max(1e-6, (now - self._last_state_at).total_seconds())
            self._state_vx = (fused_x - self._state_x) / dt
            self._state_vy = (fused_y - self._state_y) / dt
            self._state_vz = (fused_z - self._state_z) / dt
        else:
            self._state_vx = 0.0
            self._state_vy = 0.0
            self._state_vz = 0.0
        self._state_x = fused_x
        self._state_y = fused_y
        self._state_z = fused_z
        self._state_phi = fused_phi
        self._state_theta = fused_theta
        self._state_psi = fused_psi
        self._camera_alignment_available = camera_alignment[0]
        self._camera_center_offset_x = camera_alignment[1]
        self._camera_center_offset_y = camera_alignment[2]
        self._last_state_at = now

    def _encode_state(
        self,
        *,
        pre: int,
        class_l: int,
        source_mode: str,
        sources: list[str],
        fusion_quality: float,
        tracking_valid: bool,
        prediction_confidence: float,
        latency_mean: float,
        latency_max: float,
        now: datetime,
    ) -> bytes:
        payload = {
            "pre": pre,
            "classL": class_l,
            "xL": round(self._state_x, 4),
            "yL": round(self._state_y, 4),
            "zL": round(self._state_z, 4),
            "vxL": round(self._state_vx, 4),
            "vyL": round(self._state_vy, 4),
            "vzL": round(self._state_vz, 4),
            "phiL": round(self._state_phi, 4),
            "thetaL": round(self._state_theta, 4),
            "psiL": round(self._state_psi, 4),
            "camera_alignment_available": self._camera_alignment_available,
            "camera_center_offset_x": round(self._camera_center_offset_x, 4),
            "camera_center_offset_y": round(self._camera_center_offset_y, 4),
            "tracking_valid": tracking_valid,
            "fusion_quality": round(self._clamp(fusion_quality, 0.0, 1.0), 4),
            "prediction_confidence": round(self._clamp(prediction_confidence, 0.0, 1.0), 4),
            "latency_mean_sec": round(max(0.0, latency_mean), 4),
            "latency_max_sec": round(max(0.0, latency_max), 4),
            "source_mode": source_mode,
            "sources": sources,
            "timestamp": now.astimezone(timezone.utc).isoformat(),
        }
        return json.dumps(payload, ensure_ascii=False).encode("utf-8")

    def _loads_payload(self, payload: bytes) -> dict[str, Any]:
        try:
            data = json.loads(payload.decode("utf-8"))
        except Exception:
            return {}
        return data if isinstance(data, dict) else {}

    def _to_observation(self, *, source: str, data: dict[str, Any], received_at: datetime) -> _Observation:
        timestamp, time_valid, latency_sec = self._extract_timestamp(data, received_at=received_at)
        class_l = int(self._coerce_float(data.get("classL"), default=1.0) > 0.5)
        if source == "usbl":
            class_l = 1
        x, y, z = self._normalize_coordinates(source=source, data=data)
        measurement_valid = self._measurement_is_valid(source=source, data=data)
        if not measurement_valid or not time_valid:
            class_l = 0
        phi = self._coerce_float(data.get("phiL"), default=0.0)
        theta = self._coerce_float(data.get("thetaL"), default=0.0)
        psi = self._coerce_float(data.get("psiL"), default=0.0)
        camera_center_offset_x = self._extract_camera_center_offset(source=source, axis="x", data=data)
        camera_center_offset_y = self._extract_camera_center_offset(source=source, axis="y", data=data)
        quality = self._estimate_quality(source=source, data=data)
        return _Observation(
            source=source,
            timestamp=timestamp,
            class_l=class_l,
            x=x,
            y=y,
            z=z,
            phi=phi,
            theta=theta,
            psi=psi,
            camera_center_offset_x=camera_center_offset_x,
            camera_center_offset_y=camera_center_offset_y,
            measurement_valid=measurement_valid,
            time_valid=time_valid,
            latency_sec=latency_sec,
            quality=quality,
        )

    def _fuse_pose(self, observations: list[_Observation]) -> tuple[float, float, float]:
        if not observations:
            return self._state_phi, self._state_theta, self._state_psi
        camera_observations = [item for item in observations if item.source == "camera"]
        if camera_observations:
            latest_camera = max(camera_observations, key=lambda item: item.timestamp)
            return latest_camera.phi, latest_camera.theta, latest_camera.psi
        latest = max(observations, key=lambda item: item.timestamp)
        return latest.phi, latest.theta, latest.psi

    def _extract_camera_alignment(self, observations: list[_Observation]) -> tuple[bool, float, float]:
        camera_observations = [item for item in observations if item.source == "camera"]
        if not camera_observations:
            return False, 0.0, 0.0
        latest_camera = max(camera_observations, key=lambda item: item.timestamp)
        return True, latest_camera.camera_center_offset_x, latest_camera.camera_center_offset_y

    def _extract_camera_center_offset(self, *, source: str, axis: str, data: dict[str, Any]) -> float:
        if source != "camera":
            return 0.0
        if axis == "x":
            raw = self._coerce_float(data.get("xL"), default=320.0)
            offset = (raw - 320.0) / 320.0
        else:
            raw = self._coerce_float(data.get("yL"), default=240.0)
            offset = (raw - 240.0) / 240.0
        return self._clamp(offset, -1.5, 1.5)

    def _extract_timestamp(self, data: dict[str, Any], *, received_at: datetime) -> tuple[datetime, bool, float]:
        raw = data.get("timestamp")
        if raw is None:
            raw = data.get("ts")
        if raw is None:
            raw = data.get("time")
        if raw is None:
            return received_at, True, 0.0
        if isinstance(raw, str):
            try:
                parsed = datetime.fromisoformat(raw.replace("Z", "+00:00"))
            except Exception:
                return received_at, False, 0.0
            if parsed.tzinfo is None:
                timestamp = parsed.replace(tzinfo=timezone.utc)
            else:
                timestamp = parsed.astimezone(timezone.utc)
            return self._validate_timestamp(timestamp=timestamp, received_at=received_at)
        if isinstance(raw, (int, float)) and math.isfinite(float(raw)):
            value = float(raw)
            if value > 1e12:
                value = value / 1000.0
            timestamp = datetime.fromtimestamp(value, tz=timezone.utc)
            return self._validate_timestamp(timestamp=timestamp, received_at=received_at)
        return received_at, False, 0.0

    def _validate_timestamp(self, *, timestamp: datetime, received_at: datetime) -> tuple[datetime, bool, float]:
        latency_sec = (received_at - timestamp).total_seconds()
        if latency_sec < -self._clock_future_tolerance_sec:
            return received_at, False, 0.0
        if latency_sec > self._clock_stale_tolerance_sec:
            return received_at, False, latency_sec
        return timestamp, True, max(0.0, latency_sec)

    def _normalize_coordinates(self, *, source: str, data: dict[str, Any]) -> tuple[float, float, float]:
        if source == "usbl":
            x = self._coerce_float(data.get("xL", data.get("x")), default=0.0)
            y = self._coerce_float(data.get("yL", data.get("y")), default=0.0)
            z = self._coerce_float(data.get("zL", data.get("z")), default=0.0)
            return x, y, z
        if source == "sonar":
            x_px = self._coerce_float(data.get("xL"), default=0.0)
            y_px = self._coerce_float(data.get("yL"), default=0.0)
            return x_px * 0.05, y_px * 0.05, 0.0
        if source == "camera":
            x_px = self._coerce_float(data.get("xL"), default=0.0)
            y_px = self._coerce_float(data.get("yL"), default=0.0)
            z = self._coerce_float(data.get("zL"), default=0.0)
            return x_px * 0.02, y_px * 0.02, z
        return 0.0, 0.0, 0.0

    def _estimate_quality(self, *, source: str, data: dict[str, Any]) -> float:
        confidence = self._coerce_float(data.get("confidence"), default=0.7)
        confidence = min(1.0, max(0.1, confidence))
        if source == "usbl":
            base_noise = 2.4
        elif source == "sonar":
            base_noise = 1.3
        else:
            base_noise = 0.9
        return base_noise / confidence

    def _measurement_is_valid(self, *, source: str, data: dict[str, Any]) -> bool:
        if source == "usbl":
            return self._has_any_finite(data, ("xL", "x")) and self._has_any_finite(data, ("yL", "y")) and self._has_any_finite(
                data,
                ("zL", "z"),
            )
        if source in {"sonar", "camera"}:
            return self._has_any_finite(data, ("xL",)) and self._has_any_finite(data, ("yL",))
        return False

    def _has_any_finite(self, data: dict[str, Any], keys: tuple[str, ...]) -> bool:
        for key in keys:
            value = data.get(key)
            if isinstance(value, bool):
                continue
            try:
                numeric = float(value)
            except Exception:
                continue
            if math.isfinite(numeric):
                return True
        return False

    def _compute_fusion_quality(self, observations: list[_Observation]) -> float:
        if not observations:
            return 0.0
        score_sum = 0.0
        for item in observations:
            score_sum += 1.0 / (1.0 + max(0.0, item.quality))
        return self._clamp(score_sum / len(observations), 0.0, 1.0)

    def _latency_stats(self) -> tuple[float, float]:
        latencies = [item.latency_sec for item in self._observations.values() if item.time_valid]
        if not latencies:
            return 0.0, 0.0
        mean = sum(latencies) / len(latencies)
        return mean, max(latencies)

    def apply_decision_feedback(self, *, motion_payload: bytes, received_at: datetime) -> None:
        motion = self._loads_payload(motion_payload)
        if not motion:
            return
        mode = str(motion.get("mode", "")).lower()
        tracking_stage = str(motion.get("tracking_stage", "")).lower()
        if mode == "search" or tracking_stage == "target_lost":
            self._feedback_mode = "search"
            self._feedback_linear_scale = self._config.feedback_search_linear_scale
        else:
            self._feedback_mode = "tracking"
            self._feedback_linear_scale = 1.0
        self._last_state_at = max(received_at, self._last_state_at) if self._last_state_at else received_at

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

    def _clamp(self, value: float, lower: float, upper: float) -> float:
        return max(lower, min(upper, value))
