"""配置文件加载与校验逻辑。"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import yaml

from .models import (
    AppConfig,
    CameraOpenCvConfig,
    ControlProcessorConfig,
    FusionProcessorConfig,
    MqttClientConfig,
    PerceptionConfig,
    RiskProcessorConfig,
    RuntimeConfig,
    SonarOpenCvConfig,
    TopicConfig,
    YoloConfig,
)


class ConfigError(ValueError):
    pass


def _read_yaml(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as file:
        loaded = yaml.safe_load(file)
    return loaded or {}


def _read_json(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as file:
        return json.load(file)


def _require(data: dict[str, Any], key: str, source: str) -> Any:
    if key not in data:
        raise ConfigError(f"{source} 缺少必填字段: {key}")
    return data[key]


def _validate_runtime(data: dict[str, Any]) -> RuntimeConfig:
    queue_maxsize = int(_require(data, "queue_maxsize", "params.runtime"))
    worker_count = int(_require(data, "worker_count", "params.runtime"))
    poll_timeout_sec = float(_require(data, "poll_timeout_sec", "params.runtime"))
    if queue_maxsize <= 0:
        raise ConfigError("params.runtime.queue_maxsize 必须大于 0")
    if worker_count <= 0:
        raise ConfigError("params.runtime.worker_count 必须大于 0")
    if poll_timeout_sec <= 0:
        raise ConfigError("params.runtime.poll_timeout_sec 必须大于 0")
    return RuntimeConfig(
        module_name=str(_require(data, "module_name", "params.runtime")),
        queue_maxsize=queue_maxsize,
        worker_count=worker_count,
        enable_backpressure_drop_oldest=bool(
            _require(data, "enable_backpressure_drop_oldest", "params.runtime")
        ),
        poll_timeout_sec=poll_timeout_sec,
    )


def _validate_mqtt(data: dict[str, Any]) -> MqttClientConfig:
    return MqttClientConfig(
        host=str(_require(data, "host", "mqtt_client")),
        port=int(_require(data, "port", "mqtt_client")),
        keepalive=int(_require(data, "keepalive", "mqtt_client")),
        client_id=str(_require(data, "client_id", "mqtt_client")),
        qos=int(_require(data, "qos", "mqtt_client")),
        username=data.get("username"),
        password=data.get("password"),
        clean_session=bool(data.get("clean_session", True)),
    )


def _validate_topics(data: dict[str, Any]) -> TopicConfig:
    subscribe = _require(data, "subscribe", "topics")
    publish = _require(data, "publish", "topics")
    if not isinstance(subscribe, dict) or not subscribe:
        raise ConfigError("topics.subscribe 必须是非空对象")
    if not isinstance(publish, dict) or not publish:
        raise ConfigError("topics.publish 必须是非空对象")
    return TopicConfig(
        subscribe={str(k): str(v) for k, v in subscribe.items()},
        publish={str(k): str(v) for k, v in publish.items()},
    )


def _ensure_positive_odd(value: Any, source: str) -> int:
    result = int(value)
    if result <= 0 or result % 2 == 0:
        raise ConfigError(f"{source} 必须是正奇数")
    return result


def _validate_sonar_opencv(data: dict[str, Any]) -> SonarOpenCvConfig:
    return SonarOpenCvConfig(
        gaussian_kernel_size=_ensure_positive_odd(
            _require(data, "gaussian_kernel_size", "perception.sonar_opencv"),
            "perception.sonar_opencv.gaussian_kernel_size",
        ),
        canny_threshold1=int(_require(data, "canny_threshold1", "perception.sonar_opencv")),
        canny_threshold2=int(_require(data, "canny_threshold2", "perception.sonar_opencv")),
        hough_threshold=int(_require(data, "hough_threshold", "perception.sonar_opencv")),
        hough_min_line_length=int(_require(data, "hough_min_line_length", "perception.sonar_opencv")),
        hough_max_line_gap=int(_require(data, "hough_max_line_gap", "perception.sonar_opencv")),
    )


def _validate_camera_opencv(data: dict[str, Any]) -> CameraOpenCvConfig:
    return CameraOpenCvConfig(
        gaussian_kernel_size=_ensure_positive_odd(
            _require(data, "gaussian_kernel_size", "perception.camera_opencv"),
            "perception.camera_opencv.gaussian_kernel_size",
        ),
        canny_threshold1=int(_require(data, "canny_threshold1", "perception.camera_opencv")),
        canny_threshold2=int(_require(data, "canny_threshold2", "perception.camera_opencv")),
        min_area_ratio=float(_require(data, "min_area_ratio", "perception.camera_opencv")),
        min_aspect_ratio=float(_require(data, "min_aspect_ratio", "perception.camera_opencv")),
    )


def _validate_perception(data: dict[str, Any]) -> PerceptionConfig:
    sonar = _require(data, "sonar_opencv", "perception")
    camera = _require(data, "camera_opencv", "perception")
    yolo = data.get("yolo", {})
    if not isinstance(sonar, dict):
        raise ConfigError("perception.sonar_opencv 必须是对象")
    if not isinstance(camera, dict):
        raise ConfigError("perception.camera_opencv 必须是对象")
    if not isinstance(yolo, dict):
        raise ConfigError("perception.yolo 必须是对象")
    sonar_backend = str(data.get("sonar_backend", "both")).lower()
    camera_backend = str(data.get("camera_backend", "both")).lower()
    valid_backends = {"opencv", "yolo", "both"}
    if sonar_backend not in valid_backends:
        raise ConfigError("perception.sonar_backend 仅支持 opencv/yolo/both")
    if camera_backend not in valid_backends:
        raise ConfigError("perception.camera_backend 仅支持 opencv/yolo/both")
    return PerceptionConfig(
        sonar_opencv=_validate_sonar_opencv(sonar),
        camera_opencv=_validate_camera_opencv(camera),
        yolo=YoloConfig(
            sonar_model_path=(str(yolo["sonar_model_path"]) if yolo.get("sonar_model_path") else None),
            camera_model_path=(str(yolo["camera_model_path"]) if yolo.get("camera_model_path") else None),
        ),
        sonar_backend=sonar_backend,
        camera_backend=camera_backend,
    )


def _validate_fusion(data: dict[str, Any]) -> FusionProcessorConfig:
    return FusionProcessorConfig(
        enable_prediction_fusion=bool(data.get("enable_prediction_fusion", True)),
        alignment_window_sec=float(data.get("alignment_window_sec", 1.5)),
        clock_future_tolerance_sec=float(data.get("clock_future_tolerance_sec", 0.8)),
        clock_stale_tolerance_sec=float(data.get("clock_stale_tolerance_sec", 4.0)),
        prediction_tracking_dt_cap_sec=float(data.get("prediction_tracking_dt_cap_sec", 1.8)),
        prediction_search_dt_cap_sec=float(data.get("prediction_search_dt_cap_sec", 0.9)),
        prediction_tracking_scale=float(data.get("prediction_tracking_scale", 0.82)),
        prediction_search_scale=float(data.get("prediction_search_scale", 0.28)),
        prediction_decay_after_steps=int(data.get("prediction_decay_after_steps", 3)),
        prediction_decay_factor=float(data.get("prediction_decay_factor", 0.45)),
        feedback_search_linear_scale=float(data.get("feedback_search_linear_scale", 0.4)),
    )


def _validate_risk(data: dict[str, Any]) -> RiskProcessorConfig:
    return RiskProcessorConfig(
        enabled=bool(data.get("enabled", True)),
        critical_distance_m=float(data.get("critical_distance_m", 1.5)),
        high_distance_m=float(data.get("high_distance_m", 3.0)),
        medium_distance_m=float(data.get("medium_distance_m", 5.0)),
        critical_ttc_sec=float(data.get("critical_ttc_sec", 2.5)),
        high_ttc_sec=float(data.get("high_ttc_sec", 5.0)),
        medium_ttc_sec=float(data.get("medium_ttc_sec", 8.0)),
        yaw_raise_threshold_deg=float(data.get("yaw_raise_threshold_deg", 25.0)),
        yaw_raise_distance_m=float(data.get("yaw_raise_distance_m", 5.0)),
        posture_raise_threshold_deg=float(data.get("posture_raise_threshold_deg", 45.0)),
    )


def _validate_control(data: dict[str, Any]) -> ControlProcessorConfig:
    return ControlProcessorConfig(
        enable_collision_avoidance=bool(data.get("enable_collision_avoidance", True)),
        parallel_error_threshold_deg=float(data.get("parallel_error_threshold_deg", 12.0)),
        center_offset_threshold=float(data.get("center_offset_threshold", 0.12)),
        min_fusion_quality=float(data.get("min_fusion_quality", 0.12)),
        min_near_quality=float(data.get("min_near_quality", 0.2)),
        min_prediction_confidence=float(data.get("min_prediction_confidence", 0.35)),
        sonar_stable_hold_sec=float(data.get("sonar_stable_hold_sec", 1.0)),
        camera_stable_hold_sec=float(data.get("camera_stable_hold_sec", 1.5)),
        camera_alignment_hold_sec=float(data.get("camera_alignment_hold_sec", 2.0)),
        all_lost_hold_sec=float(data.get("all_lost_hold_sec", 2.0)),
        sonar_unstable_hold_sec=float(data.get("sonar_unstable_hold_sec", 1.0)),
        camera_unstable_hold_sec=float(data.get("camera_unstable_hold_sec", 1.5)),
    )


def _has_required_config_layout(root: Path) -> bool:
    config_dir = root / "config"
    required = (
        config_dir / "params.yaml",
        config_dir / "mqtt_client.yaml",
        config_dir / "topics.json",
        config_dir / "perception" / "processor.yaml",
        config_dir / "fusion" / "processor.yaml",
        config_dir / "risk" / "processor.yaml",
        config_dir / "control" / "processor.yaml",
    )
    return all(path.exists() for path in required)


def _resolve_root_dir(root_dir: Path | None) -> Path:
    if root_dir is not None:
        return root_dir
    current = Path.cwd().resolve()
    candidates = [current, *current.parents]
    for candidate in candidates:
        if _has_required_config_layout(candidate):
            return candidate
    return current


def load_app_config(root_dir: Path | None = None) -> AppConfig:
    root = _resolve_root_dir(root_dir)
    config_dir = root / "config"
    params_path = config_dir / "params.yaml"
    mqtt_path = config_dir / "mqtt_client.yaml"
    topics_path = config_dir / "topics.json"
    perception_path = config_dir / "perception" / "processor.yaml"
    fusion_path = config_dir / "fusion" / "processor.yaml"
    risk_path = config_dir / "risk" / "processor.yaml"
    control_path = config_dir / "control" / "processor.yaml"
    for path in (params_path, mqtt_path, topics_path, perception_path, fusion_path, risk_path, control_path):
        if not path.exists():
            raise ConfigError(f"配置文件不存在: {path}")

    params_raw = _read_yaml(params_path)
    runtime_raw = _require(params_raw, "runtime", "params")
    mqtt_raw = _read_yaml(mqtt_path)
    topics_raw = _read_json(topics_path)
    perception_raw = _read_yaml(perception_path)
    fusion_raw = _read_yaml(fusion_path)
    risk_raw = _read_yaml(risk_path)
    control_raw = _read_yaml(control_path)
    return AppConfig(
        runtime=_validate_runtime(runtime_raw),
        mqtt=_validate_mqtt(mqtt_raw),
        topics=_validate_topics(topics_raw),
        perception=_validate_perception(perception_raw),
        fusion=_validate_fusion(fusion_raw),
        risk=_validate_risk(risk_raw),
        control=_validate_control(control_raw),
        root_dir=root,
    )
