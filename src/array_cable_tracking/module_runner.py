"""统一程序入口，保留6种运行模式。"""

from __future__ import annotations

import argparse
import asyncio
import json
import logging
import threading
import time
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Callable

import paho.mqtt.client as mqtt

from array_cable_tracking.app import TrackingApp
from array_cable_tracking.common import build_mqtt_client, cv2, np
from array_cable_tracking.config.loader import ConfigError, load_app_config
from array_cable_tracking.image_viewer import _run_viewer


def _add_save_video_arguments(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "--save_video",
        "--save-video",
        nargs="?",
        const="auto",
        default=None,
        help="保存话题图像流到本地视频，可选传入输出路径",
    )
    parser.add_argument(
        "--save-topic-key",
        type=str,
        default="camera_raw_image",
        help="保存视频时订阅的 topic 键，默认 camera_raw_image",
    )


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="声阵缆程序统一入口")
    subparsers = parser.add_subparsers(dest="entry", required=True)

    camera_near = subparsers.add_parser("camera-near", help="纯相机近距离跟踪")
    camera_near.add_argument("--run-seconds", type=float, default=0.0, help="运行时长，0表示持续运行")
    _add_save_video_arguments(camera_near)
    camera_near.set_defaults(
        handler=lambda args: _run_tracking_entry(
            profile="camera_only",
            run_seconds=args.run_seconds,
            save_video=args.save_video,
            save_topic_key=args.save_topic_key,
        )
    )

    sonar_camera_near = subparsers.add_parser("sonar-camera-near", help="声呐+相机中距离调整+近距离跟踪")
    sonar_camera_near.add_argument("--run-seconds", type=float, default=0.0, help="运行时长，0表示持续运行")
    _add_save_video_arguments(sonar_camera_near)
    sonar_camera_near.set_defaults(
        handler=lambda args: _run_tracking_entry(
            profile="sonar_camera",
            run_seconds=args.run_seconds,
            save_video=args.save_video,
            save_topic_key=args.save_topic_key,
        )
    )

    full = subparsers.add_parser("full-flow", help="全流程")
    full.add_argument("--run-seconds", type=float, default=0.0, help="运行时长，0表示持续运行")
    _add_save_video_arguments(full)
    full.set_defaults(
        handler=lambda args: _run_tracking_entry(
            profile="full",
            run_seconds=args.run_seconds,
            save_video=args.save_video,
            save_topic_key=args.save_topic_key,
        )
    )

    camera_vis = subparsers.add_parser("camera-visualization", help="相机识别可视化")
    camera_vis.add_argument("--run-seconds", type=float, default=0.0, help="运行时长，0表示持续运行")
    camera_vis.add_argument("--window-name", type=str, default="camera-recognition", help="窗口名")
    camera_vis.add_argument(
        "--save_video",
        "--save-video",
        nargs="?",
        const="auto",
        default=None,
        help="保存可视化订阅图像流到本地视频，可选传入输出路径",
    )
    camera_vis.add_argument("--no-preview", action="store_true", help="仅保存不显示窗口")
    camera_vis.set_defaults(
        handler=lambda args: _run_image_visualization(
            topic_key="camera_progress_image",
            window_name=args.window_name,
            run_seconds=args.run_seconds,
            save_video=args.save_video,
            no_preview=args.no_preview,
        )
    )

    sonar_vis = subparsers.add_parser("sonar-visualization", help="声呐识别可视化")
    sonar_vis.add_argument("--run-seconds", type=float, default=0.0, help="运行时长，0表示持续运行")
    sonar_vis.add_argument("--window-name", type=str, default="sonar-recognition", help="窗口名")
    sonar_vis.add_argument(
        "--save_video",
        "--save-video",
        nargs="?",
        const="auto",
        default=None,
        help="保存可视化订阅图像流到本地视频，可选传入输出路径",
    )
    sonar_vis.add_argument("--no-preview", action="store_true", help="仅保存不显示窗口")
    sonar_vis.set_defaults(
        handler=lambda args: _run_image_visualization(
            topic_key="sonar_progress_image",
            window_name=args.window_name,
            run_seconds=args.run_seconds,
            save_video=args.save_video,
            no_preview=args.no_preview,
        )
    )

    fusion_vis = subparsers.add_parser("fusion-visualization", help="融合预测可视化")
    fusion_vis.add_argument("--run-seconds", type=float, default=0.0, help="运行时长，0表示持续运行")
    fusion_vis.set_defaults(handler=lambda args: _run_fusion_visualization(run_seconds=args.run_seconds))
    return parser


class _TopicVideoRecorder:
    def __init__(self, *, config: Any, topic_key: str, save_video: str) -> None:
        self._config = config
        self._topic_key = topic_key
        self._save_video = save_video
        self._connected = threading.Event()
        self._client = build_mqtt_client(
            config.mqtt,
            client_suffix="topic-video-recorder",
            connected=self._connected,
            logger=logging.getLogger("topic_video_recorder.mqtt"),
        )
        self._client.on_message = self._on_message
        self._topic = self._resolve_topic(topic_key)
        self._video_path = self._resolve_video_path(save_video, self._topic)
        self._video_writer = None
        self._received_count = 0
        self._saved_count = 0
        self._decode_fail_count = 0

    def _resolve_topic(self, topic_key: str) -> str:
        publish = self._config.topics.publish
        subscribe = self._config.topics.subscribe
        if topic_key in subscribe:
            return subscribe[topic_key]
        if topic_key in publish:
            return publish[topic_key]
        raise KeyError(f"未找到 topic 键: {topic_key}")

    def _resolve_video_path(self, raw_path: str, topic: str) -> Path:
        if raw_path == "auto":
            directory = Path("runs") / "topic_videos"
            safe_topic = topic.replace("/", "_").replace("\\", "_").strip("_")
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            return directory / f"{safe_topic}_{stamp}.mp4"
        target = Path(raw_path)
        if target.suffix == "":
            return target.with_suffix(".mp4")
        return target

    def start(self) -> None:
        if cv2 is None or np is None:
            raise RuntimeError("OpenCV 或 NumPy 不可用，无法保存话题视频")
        self._video_path.parent.mkdir(parents=True, exist_ok=True)
        self._client.connect(self._config.mqtt.host, self._config.mqtt.port, self._config.mqtt.keepalive)
        self._client.loop_start()
        if not self._connected.wait(timeout=5):
            raise TimeoutError("MQTT 连接超时")
        result, _ = self._client.subscribe(self._topic, qos=self._config.mqtt.qos)
        if result != mqtt.MQTT_ERR_SUCCESS:
            raise RuntimeError(f"订阅失败: topic={self._topic} code={result}")
        logging.info("已启用视频保存: topic=%s path=%s", self._topic, self._video_path.resolve())

    def _on_message(self, mqtt_client: mqtt.Client, userdata: object, msg: mqtt.MQTTMessage) -> None:
        self._received_count += 1
        frame = cv2.imdecode(np.frombuffer(bytes(msg.payload), dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            self._decode_fail_count += 1
            return
        if self._video_writer is None:
            height, width = frame.shape[0], frame.shape[1]
            fourcc = cv2.VideoWriter_fourcc(*"mp4v")
            self._video_writer = cv2.VideoWriter(str(self._video_path), fourcc, 10.0, (width, height))
            if not self._video_writer.isOpened():
                self._video_writer.release()
                self._video_writer = None
                raise RuntimeError(f"视频写入器打开失败: {self._video_path}")
        self._video_writer.write(frame)
        self._saved_count += 1

    def stop(self) -> None:
        try:
            self._client.loop_stop()
            self._client.disconnect()
        finally:
            if self._video_writer is not None:
                self._video_writer.release()
        logging.info(
            "视频保存结束: topic=%s 保存路径=%s 收到帧=%s 保存帧=%s 解码失败=%s",
            self._topic,
            self._video_path.resolve(),
            self._received_count,
            self._saved_count,
            self._decode_fail_count,
        )


async def _run_tracking_async(profile: str, run_seconds: float, save_video: str | None, save_topic_key: str) -> int:
    try:
        config = load_app_config()
    except ConfigError as error:
        logging.error("配置加载失败: %s", error)
        return 2
    recorder: _TopicVideoRecorder | None = None
    if save_video is not None:
        try:
            recorder = _TopicVideoRecorder(config=config, topic_key=save_topic_key, save_video=str(save_video))
            recorder.start()
        except Exception as error:
            logging.error("启用视频保存失败: %s", error)
            return 2
    app = TrackingApp(config, profile=profile)
    try:
        await app.start()
        try:
            if run_seconds > 0:
                await asyncio.sleep(run_seconds)
            else:
                while True:
                    await asyncio.sleep(3600)
        finally:
            await app.stop()
    finally:
        if recorder is not None:
            recorder.stop()
    return 0


def _run_tracking_entry(*, profile: str, run_seconds: float, save_video: str | None, save_topic_key: str) -> int:
    return asyncio.run(
        _run_tracking_async(
            profile=profile,
            run_seconds=run_seconds,
            save_video=save_video,
            save_topic_key=save_topic_key,
        )
    )


def _run_image_visualization(
    *,
    topic_key: str,
    window_name: str,
    run_seconds: float,
    save_video: str | None = None,
    no_preview: bool = False,
) -> int:
    args = SimpleNamespace(
        topic_key=topic_key,
        topic=None,
        window_name=window_name,
        run_seconds=run_seconds,
        save_video=save_video,
        no_preview=no_preview,
    )
    return _run_viewer(args)


def _format_fusion_line(payload: dict[str, Any]) -> str:
    source_mode = str(payload.get("source_mode", "-"))
    predicted = str(payload.get("pre", "-"))
    class_name = str(payload.get("classL", "-"))
    x_pos = float(payload.get("xL", 0.0))
    y_pos = float(payload.get("yL", 0.0))
    z_pos = float(payload.get("zL", 0.0))
    vx = float(payload.get("vxL", 0.0))
    vy = float(payload.get("vyL", 0.0))
    vz = float(payload.get("vzL", 0.0))
    timestamp = str(payload.get("timestamp", "-"))
    return (
        f"class={class_name} pre={predicted} mode={source_mode} "
        f"pos=({x_pos:.3f},{y_pos:.3f},{z_pos:.3f}) "
        f"vel=({vx:.3f},{vy:.3f},{vz:.3f}) ts={timestamp}"
    )


def _run_fusion_visualization(*, run_seconds: float) -> int:
    try:
        config = load_app_config()
    except ConfigError as error:
        logging.error("配置加载失败: %s", error)
        return 2
    topic = config.topics.publish["target_tracking_state"]
    connected = threading.Event()
    client = build_mqtt_client(
        config.mqtt,
        client_suffix="fusion-visualization",
        connected=connected,
        logger=logging.getLogger("fusion_visualization.mqtt"),
    )

    def _on_message(mqtt_client: mqtt.Client, userdata: object, msg: mqtt.MQTTMessage) -> None:
        try:
            payload = json.loads(msg.payload.decode("utf-8"))
        except Exception:
            logging.warning("收到无法解析的融合消息")
            return
        logging.info(_format_fusion_line(payload))

    client.on_message = _on_message
    try:
        client.connect(config.mqtt.host, config.mqtt.port, config.mqtt.keepalive)
        client.loop_start()
        if not connected.wait(timeout=5):
            logging.error("MQTT 连接超时")
            return 3
        result, _ = client.subscribe(topic, qos=config.mqtt.qos)
        if result != mqtt.MQTT_ERR_SUCCESS:
            logging.error("订阅失败: topic=%s code=%s", topic, result)
            return 4
        logging.info("开始融合预测可视化: topic=%s", topic)
        if run_seconds > 0:
            time.sleep(run_seconds)
        else:
            while True:
                time.sleep(1.0)
        return 0
    finally:
        client.loop_stop()
        client.disconnect()


def _dispatch(handler: Callable[[argparse.Namespace], int], args: argparse.Namespace) -> int:
    try:
        return handler(args)
    except KeyboardInterrupt:
        logging.info("已手动停止")
        return 0


def main() -> None:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    parser = _build_parser()
    args = parser.parse_args()
    code = _dispatch(args.handler, args)
    raise SystemExit(code)


def camera_near_main() -> None:
    raise SystemExit(_run_tracking_entry(profile="camera_only", run_seconds=0.0, save_video=None, save_topic_key="camera_raw_image"))


def sonar_camera_near_main() -> None:
    raise SystemExit(
        _run_tracking_entry(profile="sonar_camera", run_seconds=0.0, save_video=None, save_topic_key="camera_raw_image")
    )


def full_flow_main() -> None:
    raise SystemExit(_run_tracking_entry(profile="full", run_seconds=0.0, save_video=None, save_topic_key="camera_raw_image"))


def camera_visualization_main() -> None:
    raise SystemExit(_run_image_visualization(topic_key="camera_progress_image", window_name="camera-recognition", run_seconds=0.0))


def sonar_visualization_main() -> None:
    raise SystemExit(_run_image_visualization(topic_key="sonar_progress_image", window_name="sonar-recognition", run_seconds=0.0))


def fusion_visualization_main() -> None:
    raise SystemExit(_run_fusion_visualization(run_seconds=0.0))


if __name__ == "__main__":
    main()
