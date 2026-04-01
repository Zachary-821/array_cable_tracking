"""系统核心编排模块，负责消息订阅、处理链路调度与结果发布。"""

# 启用延迟注解，避免前向引用带来的类型定义顺序问题
from __future__ import annotations

# 异步运行时能力
import asyncio
import json
# 日志能力
import logging
import time
# 时间类型，用于消息时间戳传递
from datetime import datetime

# 异步消息流水线
from array_cable_tracking.bus.async_pipeline import AsyncMessagePipeline
# 总线消息结构
from array_cable_tracking.bus.messages import BusMessage
# MQTT 异步适配器
from array_cable_tracking.bus.mqtt_adapter import PahoMqttAsyncAdapter
# 全局应用配置类型
from array_cable_tracking.config.models import AppConfig
# 决策控制处理器
from array_cable_tracking.control import DecisionControlProcessor
# 融合处理器
from array_cable_tracking.fusion import TrackingFusionProcessor
# 感知处理器（相机与声呐）
from array_cable_tracking.perception import CameraProcessor, SonarProcessor
# 风险预警处理器
from array_cable_tracking.risk import CollisionWarningProcessor


# 系统主应用类，负责串联各模块并驱动消息处理链路
class TrackingApp:
    # 初始化应用：构建总线、MQTT、感知、融合、风险、控制等处理组件
    def __init__(self, config: AppConfig, *, profile: str = "full") -> None:
        # 保存配置对象
        self._config = config
        # 保存运行 profile（full/sonar_camera/camera_only）
        self._profile = profile
        # 初始化模块日志器
        self._logger = logging.getLogger(self.__class__.__name__)
        # 获取当前 asyncio 事件循环，供 MQTT 回调转发协程使用
        self._loop = asyncio.get_running_loop()
        # 构建异步流水线，参数由配置驱动
        self._pipeline = AsyncMessagePipeline(
            # 队列最大长度
            queue_maxsize=config.runtime.queue_maxsize,
            # 并行 worker 数量
            worker_count=config.runtime.worker_count,
            # 队列满时是否丢弃最旧消息
            drop_oldest_when_full=config.runtime.enable_backpressure_drop_oldest,
            # worker 轮询超时
            poll_timeout_sec=config.runtime.poll_timeout_sec,
        )
        # 构建 MQTT 异步适配器
        self._mqtt = PahoMqttAsyncAdapter(config.mqtt, self._loop)
        # 构建声呐感知处理器
        self._sonar_processor = SonarProcessor(
            # 声呐 OpenCV 参数
            opencv=config.perception.sonar_opencv,
            # 声呐 YOLO 模型路径
            yolo_model_path=config.perception.yolo.sonar_model_path,
            # 声呐识别后端模式
            backend_mode=config.perception.sonar_backend,
        )
        # 构建相机感知处理器
        self._camera_processor = CameraProcessor(
            # 相机 OpenCV 参数
            opencv=config.perception.camera_opencv,
            # 相机 YOLO 模型路径
            yolo_model_path=config.perception.yolo.camera_model_path,
            # 相机识别后端模式
            backend_mode=config.perception.camera_backend,
        )
        # 构建融合处理器
        self._fusion_processor = TrackingFusionProcessor(config=config.fusion)
        # 构建风险处理器
        self._warning_processor = CollisionWarningProcessor(config=config.risk)
        # 构建控制处理器
        self._control_processor = DecisionControlProcessor(config=config.control)
        # 缓存最近一次相机检测载荷，供风险评估使用
        self._latest_camera_detect_payload: bytes | None = None
        # 缓存最近一次相机图像载荷，供风险图像叠加使用
        self._latest_camera_image_payload: bytes | None = None
        # 记录相机输入帧计数，便于观测吞吐
        self._camera_input_count = 0
        # 记录相机输出发布计数，便于观测处理结果发布
        self._camera_output_count = 0
        self._pipeline_step_count = 0
        self._last_summary_log_at = 0.0
        self._last_tracking_stage = ""
        self._last_risk_level = ""
        self._last_motion_mode = ""
        self._sonar_input_count = 0
        self._usbl_input_count = 0

    # 启动应用：启动流水线、连接 MQTT、订阅话题
    async def start(self) -> None:
        # 启动异步流水线，并注册消息处理回调
        await self._pipeline.start(self._handle_bus_message)
        # 设置 MQTT 收包回调，将 MQTT 消息送入流水线
        self._mqtt.set_message_callback(self._produce_message)
        # 连接 MQTT Broker
        await self._mqtt.connect()
        # 依据 profile 计算订阅话题列表
        subscribe_topics = self._build_subscribe_topics()
        # 批量订阅输入话题
        await self._mqtt.subscribe_many(subscribe_topics)
        # 记录启动完成日志
        self._logger.info("系统已启动，profile=%s，订阅话题数量=%s", self._profile, len(subscribe_topics))

    # 停止应用：先断开 MQTT，再停止流水线
    async def stop(self) -> None:
        # 断开 MQTT 连接
        await self._mqtt.disconnect()
        # 停止异步流水线
        await self._pipeline.stop()
        # 记录停止日志
        self._logger.info("系统已停止")

    # MQTT 消息生产入口：将原始话题消息包装为总线消息并入队
    async def _produce_message(self, topic: str, payload: bytes) -> None:
        # 构建标准总线消息对象
        message = BusMessage.create(source="mqtt", topic=topic, payload=payload)
        # 推送到异步流水线
        await self._pipeline.publish(message)
        # 对相机原始图像输入做计数与采样日志
        if topic == self._config.topics.subscribe["camera_raw_image"]:
            # 输入计数递增
            self._camera_input_count += 1
            # 首帧与每 10 帧打印一次日志
            if self._camera_input_count == 1 or self._camera_input_count % 10 == 0:
                # 记录输入图像统计信息
                self._logger.info(
                    "收到光学原始图像: count=%s bytes=%s topic=%s",
                    self._camera_input_count,
                    len(payload),
                    topic,
                )
        elif topic == self._config.topics.subscribe["sonar_raw_image"]:
            self._sonar_input_count += 1
            if self._sonar_input_count == 1 or self._sonar_input_count % 10 == 0:
                self._logger.info(
                    "收到声呐原始图像: count=%s bytes=%s topic=%s",
                    self._sonar_input_count,
                    len(payload),
                    topic,
                )
        elif topic == self._config.topics.subscribe["usbl_position"]:
            self._usbl_input_count += 1
            if self._usbl_input_count == 1 or self._usbl_input_count % 10 == 0:
                self._logger.info(
                    "收到USBL定位: count=%s bytes=%s topic=%s",
                    self._usbl_input_count,
                    len(payload),
                    topic,
                )

    # 根据运行 profile 构建订阅话题列表
    def _build_subscribe_topics(self) -> list[str]:
        # 读取订阅话题映射
        subscribe = self._config.topics.subscribe
        # 仅相机场景：只订阅相机原图
        if self._profile == "camera_only":
            return [subscribe["camera_raw_image"]]
        # 声呐+相机场景：订阅声呐原图与相机原图
        if self._profile == "sonar_camera":
            return [subscribe["sonar_raw_image"], subscribe["camera_raw_image"]]
        # full 场景：订阅全部输入话题（声呐/相机/USBL）
        return list(subscribe.values())

    # 流水线消费者回调：处理并转发每条总线消息
    async def _handle_bus_message(self, message: BusMessage) -> None:
        # 计算该输入消息应产生的输出话题与载荷列表
        forward_payloads = self._resolve_forward_payloads(message.topic, message.payload, message.received_at)
        # 没有可转发结果时直接返回
        if not forward_payloads:
            # 调试日志记录未命中规则的话题
            self._logger.debug("未匹配转发规则: %s", message.topic)
            return
        # 逐条发布输出载荷到目标话题
        for topic, payload in forward_payloads:
            # 发布单条消息
            await self._mqtt.publish(topic, payload)
            # 如果来源是相机原图，做输出统计日志
            if message.topic == self._config.topics.subscribe["camera_raw_image"]:
                # 输出计数递增
                self._camera_output_count += 1
                # 前 3 条和核心相机输出话题始终记录日志
                if self._camera_output_count <= 3 or topic in {
                    self._config.topics.publish["camera_progress_image"],
                    self._config.topics.publish["camera_detect"],
                }:
                    # 打印发布统计信息
                    self._logger.info(
                        "发布光学处理结果: source=%s target=%s bytes=%s output_index=%s",
                        message.topic,
                        topic,
                        len(payload),
                        self._camera_output_count,
                    )
            else:
                # 非相机来源默认打印调试级转发日志
                self._logger.debug("消息转发: %s -> %s", message.topic, topic)

    # 将输入话题消息转换为一组待发布输出（核心路由与处理逻辑）
    def _resolve_forward_payloads(
        self,
        # 输入话题
        incoming_topic: str,
        # 输入载荷
        payload: bytes,
        # 输入接收时间
        received_at: datetime,
        # 返回值：[(发布话题, 发布载荷), ...]
    ) -> list[tuple[str, bytes]]:
        # sonar_camera 或 camera_only 模式下忽略 USBL 输入
        if incoming_topic == self._config.topics.subscribe["usbl_position"] and self._profile in {"sonar_camera", "camera_only"}:
            return []
        # camera_only 模式下忽略声呐输入
        if incoming_topic == self._config.topics.subscribe["sonar_raw_image"] and self._profile == "camera_only":
            return []
        # 处理声呐原图输入
        if incoming_topic == self._config.topics.subscribe["sonar_raw_image"]:
            # 声呐识别：得到标注图与检测结果
            outputs = self._sonar_processor.process(payload)
            # 声呐检测结果进入融合模块
            fused_payload = self._fusion_processor.update(
                source="sonar",
                payload=outputs.detect_payload,
                received_at=received_at,
            )
            # 基于融合结果生成风险与控制输出
            risk_payloads, control_payloads = self._build_controlled_payloads(
                fused_payload=fused_payload,
                received_at=received_at,
            )
            # 返回声呐链路对应的全部发布消息
            return [
                (self._config.topics.publish["sonar_progress_image"], outputs.image_payload),
                (self._config.topics.publish["sonar_detect"], outputs.detect_payload),
                (self._config.topics.publish["target_tracking_state"], fused_payload),
                *risk_payloads,
                *control_payloads,
            ]
        # 处理相机原图输入
        if incoming_topic == self._config.topics.subscribe["camera_raw_image"]:
            # 相机识别：得到标注图与检测结果
            outputs = self._camera_processor.process(payload)
            # 缓存最近相机检测结果，供风险模块使用
            self._latest_camera_detect_payload = outputs.detect_payload
            # 缓存最近相机图像，供风险图像叠加使用
            self._latest_camera_image_payload = outputs.image_payload
            # 相机检测结果进入融合模块
            fused_payload = self._fusion_processor.update(
                source="camera",
                payload=outputs.detect_payload,
                received_at=received_at,
            )
            # 基于融合结果生成风险与控制输出
            risk_payloads, control_payloads = self._build_controlled_payloads(
                fused_payload=fused_payload,
                received_at=received_at,
            )
            # 返回相机链路对应的全部发布消息
            return [
                (self._config.topics.publish["camera_progress_image"], outputs.image_payload),
                (self._config.topics.publish["camera_detect"], outputs.detect_payload),
                (self._config.topics.publish["target_tracking_state"], fused_payload),
                *risk_payloads,
                *control_payloads,
            ]
        # 处理 USBL 输入
        if incoming_topic == self._config.topics.subscribe["usbl_position"]:
            # USBL 数据直接进入融合模块
            fused_payload = self._fusion_processor.update(
                source="usbl",
                payload=payload,
                received_at=received_at,
            )
            # 基于融合结果生成风险与控制输出
            risk_payloads, control_payloads = self._build_controlled_payloads(
                fused_payload=fused_payload,
                received_at=received_at,
            )
            # 返回 USBL 链路对应的全部发布消息
            return [
                (self._config.topics.publish["target_tracking_state"], fused_payload),
                *risk_payloads,
                *control_payloads,
            ]
        # 未匹配到任何输入话题时返回空
        return []

    # 基于融合结果统一生成风险输出与控制输出
    def _build_controlled_payloads(
        self,
        *,
        # 融合模块输出载荷
        fused_payload: bytes,
        # 当前处理时间
        received_at: datetime,
        # 返回值：风险发布列表、控制发布列表
    ) -> tuple[list[tuple[str, bytes]], list[tuple[str, bytes]]]:
        # 先评估碰撞风险并生成风险三类输出
        warning_outputs = self._warning_processor.evaluate(
            tracking_payload=fused_payload,
            camera_detect_payload=self._latest_camera_detect_payload,
            image_payload=self._latest_camera_image_payload,
            received_at=received_at,
        )
        # 再根据融合状态与风险状态生成控制输出
        control_outputs = self._control_processor.evaluate(
            tracking_payload=fused_payload,
            warning_payload=warning_outputs.warning_payload,
            received_at=received_at,
        )
        self._fusion_processor.apply_decision_feedback(
            motion_payload=control_outputs.motion_payload,
            received_at=received_at,
        )
        self._log_runtime_summary(
            fused_payload=fused_payload,
            warning_payload=warning_outputs.warning_payload,
            motion_payload=control_outputs.motion_payload,
        )
        # 风险模块对应的发布消息列表
        risk_payloads = [
            (self._config.topics.publish["collision_warning"], warning_outputs.warning_payload),
            (self._config.topics.publish["collision_warning_detect"], warning_outputs.detect_payload),
            (self._config.topics.publish["collision_warning_image"], warning_outputs.image_payload),
        ]
        # 控制模块对应的发布消息列表
        control_payloads = [
            (self._config.topics.publish["rov_motion_command"], control_outputs.motion_payload),
            (self._config.topics.publish["collision_avoidance_command"], control_outputs.avoidance_payload),
        ]
        # 返回风险与控制两组消息
        return risk_payloads, control_payloads

    def _loads_json_payload(self, payload: bytes) -> dict[str, object]:
        try:
            data = json.loads(payload.decode("utf-8"))
        except Exception:
            return {}
        return data if isinstance(data, dict) else {}

    def _log_runtime_summary(self, *, fused_payload: bytes, warning_payload: bytes, motion_payload: bytes) -> None:
        tracking = self._loads_json_payload(fused_payload)
        warning = self._loads_json_payload(warning_payload)
        motion = self._loads_json_payload(motion_payload)
        self._pipeline_step_count += 1
        tracking_stage = str(motion.get("tracking_stage", "-"))
        risk_level = str(warning.get("risk_level", "none"))
        motion_mode = str(motion.get("mode", "-"))
        if (
            tracking_stage != self._last_tracking_stage
            or risk_level != self._last_risk_level
            or motion_mode != self._last_motion_mode
        ):
            self._logger.info(
                "链路状态变更: step=%s stage=%s risk=%s mode=%s source_mode=%s",
                self._pipeline_step_count,
                tracking_stage,
                risk_level,
                motion_mode,
                str(tracking.get("source_mode", "-")),
            )
            self._last_tracking_stage = tracking_stage
            self._last_risk_level = risk_level
            self._last_motion_mode = motion_mode
        now = time.monotonic()
        if self._pipeline_step_count == 1 or now - self._last_summary_log_at >= 2.0:
            self._logger.info(
                "链路摘要: step=%s classL=%s source_mode=%s fusion_quality=%s risk_score=%s motion=(%s,%s,%s,yaw=%s)",
                self._pipeline_step_count,
                tracking.get("classL", "-"),
                tracking.get("source_mode", "-"),
                tracking.get("fusion_quality", "-"),
                warning.get("risk_score", "-"),
                motion.get("x", "-"),
                motion.get("y", "-"),
                motion.get("z", "-"),
                motion.get("yaw", "-"),
            )
            self._last_summary_log_at = now
