"""配置数据模型定义。"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path


@dataclass(slots=True)
class RuntimeConfig:
    module_name: str
    queue_maxsize: int
    worker_count: int
    enable_backpressure_drop_oldest: bool
    poll_timeout_sec: float


@dataclass(slots=True)
class MqttClientConfig:
    host: str
    port: int
    keepalive: int
    client_id: str
    qos: int
    username: str | None = None
    password: str | None = None
    clean_session: bool = True


@dataclass(slots=True)
class TopicConfig:
    subscribe: dict[str, str]
    publish: dict[str, str]


@dataclass(slots=True)
class SonarOpenCvConfig:
    gaussian_kernel_size: int
    canny_threshold1: int
    canny_threshold2: int
    hough_threshold: int
    hough_min_line_length: int
    hough_max_line_gap: int


@dataclass(slots=True)
class CameraOpenCvConfig:
    gaussian_kernel_size: int
    canny_threshold1: int
    canny_threshold2: int
    min_area_ratio: float
    min_aspect_ratio: float


@dataclass(slots=True)
class YoloConfig:
    sonar_model_path: str | None = None
    camera_model_path: str | None = None


@dataclass(slots=True)
class PerceptionConfig:
    sonar_opencv: SonarOpenCvConfig
    camera_opencv: CameraOpenCvConfig
    yolo: YoloConfig
    sonar_backend: str = "both"
    camera_backend: str = "both"


@dataclass(slots=True)
class FusionProcessorConfig:
    enable_prediction_fusion: bool
    alignment_window_sec: float
    clock_future_tolerance_sec: float
    clock_stale_tolerance_sec: float
    prediction_tracking_dt_cap_sec: float
    prediction_search_dt_cap_sec: float
    prediction_tracking_scale: float
    prediction_search_scale: float
    prediction_decay_after_steps: int
    prediction_decay_factor: float
    feedback_search_linear_scale: float


@dataclass(slots=True)
class RiskProcessorConfig:
    enabled: bool
    critical_distance_m: float
    high_distance_m: float
    medium_distance_m: float
    critical_ttc_sec: float
    high_ttc_sec: float
    medium_ttc_sec: float
    yaw_raise_threshold_deg: float
    yaw_raise_distance_m: float
    posture_raise_threshold_deg: float


@dataclass(slots=True)
class ControlProcessorConfig:
    enable_collision_avoidance: bool
    parallel_error_threshold_deg: float
    center_offset_threshold: float
    min_fusion_quality: float
    min_near_quality: float
    min_prediction_confidence: float
    sonar_stable_hold_sec: float
    camera_stable_hold_sec: float
    camera_alignment_hold_sec: float
    all_lost_hold_sec: float
    sonar_unstable_hold_sec: float
    camera_unstable_hold_sec: float


@dataclass(slots=True)
class AppConfig:
    runtime: RuntimeConfig
    mqtt: MqttClientConfig
    topics: TopicConfig
    perception: PerceptionConfig
    fusion: FusionProcessorConfig
    risk: RiskProcessorConfig
    control: ControlProcessorConfig
    root_dir: Path = field(repr=False)
