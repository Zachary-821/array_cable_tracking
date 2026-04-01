"""决策与控制指令生成处理器。"""

# 启用延迟注解，优化类型引用顺序
from __future__ import annotations

# JSON 编解码
import json
# 数学计算工具
import math
# dataclass 声明
from dataclasses import dataclass
# 时间与时区工具
from datetime import datetime, timezone
# 通用类型注解
from typing import Any

from array_cable_tracking.config.models import ControlProcessorConfig


# 控制模块输出结构：运动控制指令 + 避碰控制指令
@dataclass(slots=True)
class DecisionControlOutputs:
    # 运动控制 JSON（二进制 UTF-8）
    motion_payload: bytes
    # 避碰控制 JSON（二进制 UTF-8）
    avoidance_payload: bytes


# 决策控制处理器：根据跟踪状态和风险状态输出控制命令
class DecisionControlProcessor:
    # 初始化内部状态
    def __init__(self, *, config: ControlProcessorConfig | None = None) -> None:
        self._config = config or ControlProcessorConfig(
            enable_collision_avoidance=True,
            parallel_error_threshold_deg=12.0,
            center_offset_threshold=0.12,
            min_fusion_quality=0.12,
            min_near_quality=0.2,
            min_prediction_confidence=0.35,
            sonar_stable_hold_sec=1.0,
            camera_stable_hold_sec=1.5,
            camera_alignment_hold_sec=2.0,
            all_lost_hold_sec=2.0,
            sonar_unstable_hold_sec=1.0,
            camera_unstable_hold_sec=1.5,
        )
        # 最近一次检测到目标的时间
        self._last_detected_at: datetime | None = None
        # 搜索模式下的扫描方向角（用于左右交替扫描）
        self._search_heading_deg = -35.0
        self._stage = "target_lost"
        self._camera_stable_since: datetime | None = None
        self._sonar_stable_since: datetime | None = None
        self._all_lost_since: datetime | None = None
        self._camera_unstable_since: datetime | None = None
        self._sonar_unstable_since: datetime | None = None
        self._camera_alignment_since: datetime | None = None
        self._parallel_error_threshold_deg = self._config.parallel_error_threshold_deg
        self._center_offset_threshold = self._config.center_offset_threshold
        self._min_fusion_quality = self._config.min_fusion_quality
        self._min_near_quality = self._config.min_near_quality
        self._min_prediction_confidence = self._config.min_prediction_confidence

    # 主入口：输入 tracking 与 warning，输出 motion 与 avoidance
    def evaluate(
        self,
        *,
        # 融合跟踪状态 JSON bytes
        tracking_payload: bytes,
        # 风险评估状态 JSON bytes
        warning_payload: bytes,
        # 当前处理时刻
        received_at: datetime,
        # 返回控制输出结构
    ) -> DecisionControlOutputs:
        # 解析跟踪状态
        tracking = self._loads_payload(tracking_payload)
        # 解析风险状态
        warning = self._loads_payload(warning_payload)
        # 构建中间跟踪信息（是否检测、距离、阶段、丢失时长等）
        tracking_info = self._build_tracking_info(tracking=tracking, received_at=received_at)
        # 先生成避碰指令（用于约束后续运动指令）
        avoidance = self._build_avoidance_command(
            tracking=tracking_info,
            warning=warning,
            received_at=received_at,
        )
        # 再生成运动指令（会参考避碰速度上限）
        motion = self._build_motion_command(
            tracking=tracking_info,
            warning=warning,
            avoidance=avoidance,
            received_at=received_at,
        )
        # 返回编码后的 JSON bytes
        return DecisionControlOutputs(
            motion_payload=json.dumps(motion, ensure_ascii=False).encode("utf-8"),
            avoidance_payload=json.dumps(avoidance, ensure_ascii=False).encode("utf-8"),
        )

    # 构建统一跟踪信息：检测状态、坐标、距离、阶段、丢失时间
    def _build_tracking_info(self, *, tracking: dict[str, Any], received_at: datetime) -> dict[str, Any]:
        # classL > 0.5 视为检测到目标
        raw_detected = int(self._coerce_float(tracking.get("classL"), default=0.0) > 0.5) == 1
        pre = int(self._coerce_float(tracking.get("pre"), default=0.0))
        source_mode = str(tracking.get("source_mode", ""))
        prediction_only = pre == 1 or source_mode == "prediction"
        tracking_valid = bool(tracking.get("tracking_valid", raw_detected))
        fusion_quality = self._coerce_float(tracking.get("fusion_quality"), default=1.0 if raw_detected else 0.0)
        prediction_confidence = self._coerce_float(tracking.get("prediction_confidence"), default=1.0 if not prediction_only else 0.0)
        quality_ok = fusion_quality >= self._min_fusion_quality
        confidence_ok = prediction_confidence >= self._min_prediction_confidence
        detected = raw_detected and (not prediction_only) and tracking_valid and quality_ok and confidence_ok
        # 读取目标坐标
        x = self._coerce_float(tracking.get("xL"), default=0.0)
        y = self._coerce_float(tracking.get("yL"), default=0.0)
        z = self._coerce_float(tracking.get("zL"), default=0.0)
        psi = self._coerce_float(tracking.get("psiL"), default=0.0)
        camera_alignment_available = bool(tracking.get("camera_alignment_available", False))
        camera_center_offset_x = self._coerce_float(tracking.get("camera_center_offset_x"), default=0.0)
        camera_center_offset_y = self._coerce_float(tracking.get("camera_center_offset_y"), default=0.0)
        camera_center_offset_x = self._clamp(camera_center_offset_x, -2.0, 2.0)
        camera_center_offset_y = self._clamp(camera_center_offset_y, -2.0, 2.0)
        distance = math.sqrt(x * x + y * y + z * z)
        raw_sources = tracking.get("sources")
        sources = [str(item) for item in raw_sources] if isinstance(raw_sources, list) else []
        has_source_meta = bool(sources) or source_mode in {"single", "multi", "prediction"}
        if has_source_meta:
            camera_available = detected and "camera" in sources
            sonar_available = detected and "sonar" in sources
            parallel_error_deg = abs(self._angle_diff_deg(psi, 0.0))
            camera_parallel = camera_available and parallel_error_deg <= self._parallel_error_threshold_deg
            camera_centered = (
                camera_available
                and camera_alignment_available
                and abs(camera_center_offset_x) <= self._center_offset_threshold
                and abs(camera_center_offset_y) <= self._center_offset_threshold
            )
            camera_aligned = camera_parallel and camera_centered
            all_lost = not detected
            self._camera_stable_since = self._update_since(self._camera_stable_since, camera_available, received_at)
            self._sonar_stable_since = self._update_since(self._sonar_stable_since, sonar_available, received_at)
            self._camera_alignment_since = self._update_since(self._camera_alignment_since, camera_aligned, received_at)
            self._all_lost_since = self._update_since(self._all_lost_since, all_lost, received_at)
            self._camera_unstable_since = self._update_since(
                self._camera_unstable_since,
                not camera_available,
                received_at,
            )
            self._sonar_unstable_since = self._update_since(
                self._sonar_unstable_since,
                not sonar_available,
                received_at,
            )
            stage = self._stage
            if self._elapsed_seconds(self._all_lost_since, received_at) >= self._config.all_lost_hold_sec:
                stage = "target_lost"
            elif stage == "target_lost":
                if detected:
                    stage = "far_guidance"
            elif stage == "far_guidance":
                if self._elapsed_seconds(self._sonar_stable_since, received_at) >= self._config.sonar_stable_hold_sec or self._elapsed_seconds(
                    self._camera_stable_since, received_at
                ) >= self._config.camera_stable_hold_sec:
                    stage = "mid_adjustment"
            elif stage == "mid_adjustment":
                if (
                    self._elapsed_seconds(self._camera_alignment_since, received_at) >= self._config.camera_alignment_hold_sec
                    and fusion_quality >= self._min_near_quality
                ):
                    stage = "near_precision"
                elif self._elapsed_seconds(self._sonar_unstable_since, received_at) >= self._config.sonar_unstable_hold_sec and self._elapsed_seconds(
                    self._camera_unstable_since, received_at
                ) >= self._config.camera_unstable_hold_sec:
                    stage = "far_guidance"
            else:
                if self._elapsed_seconds(self._camera_unstable_since, received_at) >= self._config.camera_alignment_hold_sec:
                    stage = "mid_adjustment"
            self._stage = stage
        elif detected:
            self._last_detected_at = received_at
            lost_sec = 0.0
            if self._stage == "target_lost":
                stage = "far_guidance"
            else:
                stage = self._stage
            self._stage = stage
        else:
            stage = "target_lost"
            self._stage = stage
        if detected:
            self._last_detected_at = received_at
            lost_sec = 0.0
        else:
            lost_sec = self._calc_lost_seconds(received_at)
        return {
            "detected": detected,
            "x": x,
            "y": y,
            "z": z,
            "psi": psi,
            "camera_alignment_available": camera_alignment_available,
            "camera_center_offset_x": camera_center_offset_x,
            "camera_center_offset_y": camera_center_offset_y,
            "tracking_valid": tracking_valid,
            "pre": pre,
            "fusion_quality": fusion_quality,
            "prediction_confidence": prediction_confidence,
            "distance": distance,
            "stage": stage,
            "lost_sec": lost_sec,
            "source_mode": source_mode,
            "sources": sources,
        }

    # 构建避碰控制指令：依据风险等级决定是否启用及策略强度
    def _build_avoidance_command(
        self,
        *,
        # 统一跟踪信息
        tracking: dict[str, Any],
        # 风险状态信息
        warning: dict[str, Any],
        # 当前处理时间
        received_at: datetime,
        # 返回避碰指令对象
    ) -> dict[str, Any]:
        # 风险等级（统一转小写）
        level = str(warning.get("risk_level", "none")).lower()
        if not self._config.enable_collision_avoidance:
            level = "none"
        # 风险分值
        score = int(self._coerce_float(warning.get("risk_score"), default=0.0))
        # 目标方位角（目标在艇体坐标系中的方向）
        bearing_deg = math.degrees(math.atan2(tracking["y"], tracking["x"])) if tracking["distance"] > 1e-6 else 0.0
        # 避碰航向：在目标方位基础上偏转 90 度，并归一化到 [-180, 180]
        avoid_heading_deg = ((bearing_deg + 90.0 + 180.0) % 360.0) - 180.0
        # 默认策略：仅监测，不启用避碰
        action = "monitor"
        enabled = False
        emergency_takeover = False
        speed_limit = 1.0
        lateral_speed = 0.0
        reverse_speed = 0.0
        hover = False
        # 中/高/紧急风险：启用避碰并重构路径
        if level in {"medium", "high", "critical"}:
            enabled = True
            action = "reconstruct_path"
            # medium 风险速度上限略高；high/critical 更保守
            speed_limit = 0.45 if level == "medium" else 0.3
            # 按目标左右位置给出横移方向
            lateral_speed = 0.35 if tracking["y"] >= 0 else -0.35
        # high 风险追加一定后退速度
        if level == "high":
            reverse_speed = 0.2
        # critical 风险触发应急接管悬停策略
        if level == "critical":
            action = "emergency_takeover_hover"
            emergency_takeover = True
            hover = True
            # 应急接管下速度上限归零
            speed_limit = 0.0
            lateral_speed = 0.0
            # 负值表示快速后退
            reverse_speed = -0.45
        # 输出避碰指令
        return {
            "enable_avoidance": enabled,
            "risk_level": level,
            "risk_score": score,
            "action": action,
            "speed_limit_mps": speed_limit,
            "lateral_speed_mps": round(lateral_speed, 3),
            "reverse_speed_mps": round(reverse_speed, 3),
            "avoid_heading_deg": round(avoid_heading_deg, 3),
            "emergency_takeover": emergency_takeover,
            "hover": hover,
            "tracking_stage": tracking["stage"],
            "timestamp": received_at.astimezone(timezone.utc).isoformat(),
        }

    # 构建运动控制指令：跟踪模式、搜索模式或应急接管模式
    def _build_motion_command(
        self,
        *,
        # 统一跟踪信息
        tracking: dict[str, Any],
        # 风险状态信息
        warning: dict[str, Any],
        # 避碰指令（用于速度限幅与接管判断）
        avoidance: dict[str, Any],
        # 当前处理时间
        received_at: datetime,
        # 返回运动控制指令对象
    ) -> dict[str, Any]:
        # 避碰模块要求应急接管时，直接输出静止指令
        if bool(avoidance["emergency_takeover"]):
            return {
                "mode": "emergency_takeover",
                "tracking_stage": tracking["stage"],
                "target_detected": tracking["detected"],
                "x": 0,
                "y": 0,
                "z": 0,
                "yaw": 0,
                "search_pattern": "none",
                "lost_duration_sec": round(tracking["lost_sec"], 3),
                "risk_level": str(warning.get("risk_level", "none")).lower(),
                "timestamp": received_at.astimezone(timezone.utc).isoformat(),
            }
        # 有目标时进入跟踪控制
        if tracking["detected"]:
            command = self._build_tracking_command(tracking=tracking)
        # 无目标时进入搜索控制
        else:
            command = self._build_search_command(lost_sec=tracking["lost_sec"])
        speed_limit = self._coerce_float(avoidance.get("speed_limit_mps"), default=1.0)
        base_max_speed = self._coerce_float(command.get("_max_speed"), default=1.0)
        if speed_limit <= 0.0:
            scale = 0.0
        else:
            scale = min(1.0, speed_limit / max(1e-6, base_max_speed))
        vx = self._coerce_float(command.get("_vx"), default=0.0) * scale
        vy = self._coerce_float(command.get("_vy"), default=0.0) * scale
        vz = self._coerce_float(command.get("_vz"), default=0.0) * scale
        yaw_rate = self._coerce_float(command.get("_yaw_rate"), default=0.0) * scale
        command["x"] = self._to_discrete_gear(vx, max_abs=speed_limit)
        command["y"] = self._to_discrete_gear(vy, max_abs=speed_limit)
        command["z"] = self._to_discrete_gear(vz, max_abs=speed_limit)
        command["yaw"] = self._to_discrete_gear(yaw_rate, max_abs=20.0)
        command.pop("_vx", None)
        command.pop("_vy", None)
        command.pop("_vz", None)
        command.pop("_yaw_rate", None)
        command.pop("_max_speed", None)
        command["risk_level"] = str(warning.get("risk_level", "none")).lower()
        command["timestamp"] = received_at.astimezone(timezone.utc).isoformat()
        return command

    # 目标已检测时的跟踪控制律
    def _build_tracking_command(self, *, tracking: dict[str, Any]) -> dict[str, Any]:
        # 读取目标位置
        x = tracking["x"]
        y = tracking["y"]
        z = tracking["z"]
        # 距离最小做保护，防止除零
        distance = max(1e-6, tracking["distance"])
        # 远距阶段：增益和速度上限更高
        if tracking["stage"] == "far_guidance":
            kx = 0.35
            ky = 0.22
            kz = 0.15
            max_speed = 1.1
        # 中距阶段：适中增益与速度
        elif tracking["stage"] == "mid_adjustment":
            kx = 0.25
            ky = 0.18
            kz = 0.13
            max_speed = 0.7
        # 近距阶段：低增益、低速度，增强稳定性
        else:
            kx = 0.16
            ky = 0.12
            kz = 0.1
            max_speed = 0.35
        # 基于比例增益计算三轴速度，并做限幅
        vx = self._clamp(kx * x, -max_speed, max_speed)
        vy = self._clamp(ky * y, -max_speed, max_speed)
        vz = self._clamp(kz * z, -0.25, 0.25)
        # 偏航角速度根据横向偏差生成，并限制在 [-20, 20] 度/秒
        yaw_rate = self._clamp(math.degrees(math.atan2(y, max(x, 1e-6))) * 0.35, -20.0, 20.0)
        if tracking["stage"] == "mid_adjustment":
            camera_available = "camera" in tracking["sources"]
            camera_alignment_available = bool(tracking["camera_alignment_available"])
            center_offset_x = tracking["camera_center_offset_x"]
            center_offset_y = tracking["camera_center_offset_y"]
            if camera_available and camera_alignment_available:
                alignment_yaw = self._clamp(-tracking["psi"] * 0.45, -18.0, 18.0)
                alignment_vy = self._clamp(center_offset_x * 0.3, -0.22, 0.22)
                alignment_vz = self._clamp(center_offset_y * 0.22, -0.2, 0.2)
                yaw_rate = self._clamp(0.35 * yaw_rate + 0.65 * alignment_yaw, -20.0, 20.0)
                vy = self._clamp(0.45 * vy + 0.55 * alignment_vy, -max_speed, max_speed)
                vz = self._clamp(0.45 * vz + 0.55 * alignment_vz, -0.25, 0.25)
                if abs(tracking["psi"]) > self._parallel_error_threshold_deg or abs(center_offset_x) > self._center_offset_threshold:
                    vx = self._clamp(vx, -0.15, 0.15)
        return {
            "mode": "tracking",
            "tracking_stage": tracking["stage"],
            "target_detected": True,
            "search_pattern": "none",
            "lost_duration_sec": 0.0,
            "target_distance_m": round(distance, 3),
            "_vx": round(vx, 3),
            "_vy": round(vy, 3),
            "_vz": round(vz, 3),
            "_yaw_rate": round(yaw_rate, 3),
            "_max_speed": round(max_speed, 3),
        }

    # 目标丢失时的搜索控制律
    def _build_search_command(self, *, lost_sec: float) -> dict[str, Any]:
        # 短时丢失：预测保持，低速直行
        if lost_sec < 3.0:
            pattern = "prediction_hold"
            vx = 0.12
            vy = 0.0
            yaw_rate = 0.0
            max_speed = 0.2
        # 中时丢失：往返扫掠搜索
        elif lost_sec < 12.0:
            pattern = "sweep_search"
            # 每次切换左右扫描方向
            self._search_heading_deg = -self._search_heading_deg
            vx = 0.2
            vy = 0.06 if self._search_heading_deg > 0 else -0.06
            yaw_rate = 12.0 if self._search_heading_deg > 0 else -12.0
            max_speed = 0.3
        # 长时丢失：原地扫描
        else:
            pattern = "stationary_scan"
            vx = 0.0
            vy = 0.0
            yaw_rate = 16.0 if self._search_heading_deg > 0 else -16.0
            max_speed = 0.12
            # 周期交替扫描方向
            self._search_heading_deg = -self._search_heading_deg
        return {
            "mode": "search",
            "tracking_stage": "target_lost",
            "target_detected": False,
            "search_pattern": pattern,
            "lost_duration_sec": round(lost_sec, 3),
            "target_distance_m": None,
            "_vx": round(vx, 3),
            "_vy": round(vy, 3),
            "_vz": 0.0,
            "_yaw_rate": round(yaw_rate, 3),
            "_max_speed": round(max_speed, 3),
        }

    def _to_discrete_gear(self, value: float, *, max_abs: float) -> int:
        if max_abs <= 1e-6:
            return 0
        ratio = abs(value) / max_abs
        if ratio < 0.1:
            return 0
        level = min(5, max(1, int(math.ceil(ratio * 5.0))))
        return level if value >= 0 else -level

    def _update_since(self, since: datetime | None, active: bool, now: datetime) -> datetime | None:
        if not active:
            return None
        return since or now

    def _elapsed_seconds(self, since: datetime | None, now: datetime) -> float:
        if since is None:
            return 0.0
        return max(0.0, (now - since).total_seconds())

    def _angle_diff_deg(self, a: float, b: float) -> float:
        return (a - b + 180.0) % 360.0 - 180.0

    # 计算目标已丢失时长（秒）
    def _calc_lost_seconds(self, received_at: datetime) -> float:
        # 从未检测到目标时返回较大默认值
        if self._last_detected_at is None:
            return 99.0
        # 返回当前时刻与上次检测时刻的秒差
        return max(0.0, (received_at - self._last_detected_at).total_seconds())

    # 将 JSON bytes 解析为 dict，失败时返回空对象
    def _loads_payload(self, payload: bytes) -> dict[str, Any]:
        # 解析 UTF-8 JSON
        try:
            data = json.loads(payload.decode("utf-8"))
        # 任意异常统一降级为空
        except Exception:
            return {}
        # 仅接受对象类型，其他类型降级为空
        return data if isinstance(data, dict) else {}

    # 安全地把任意值转为 float，不可用时返回默认值
    def _coerce_float(self, value: Any, *, default: float) -> float:
        # bool 不作为数值使用
        if isinstance(value, bool):
            return default
        # 尝试转换为浮点数
        try:
            result = float(value)
        # 转换失败时返回默认值
        except Exception:
            return default
        # 非有限数（NaN/Inf）返回默认值
        if not math.isfinite(result):
            return default
        # 返回有效浮点值
        return result

    # 数值限幅函数，将 value 限制在 [lower, upper]
    def _clamp(self, value: float, lower: float, upper: float) -> float:
        return max(lower, min(upper, value))
