"""MQTT 图像订阅与可视化工具，用于观察处理结果图像。"""

from __future__ import annotations

import argparse
import logging
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Any

import paho.mqtt.client as mqtt

from array_cable_tracking.common import build_mqtt_client, cv2, np
from array_cable_tracking.config.loader import ConfigError, load_app_config


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="MQTT 图像话题 OpenCV 可视化工具")
    parser.add_argument(
        "--topic-key",
        type=str,
        default="camera_progress_image",
        help="使用配置中的 topic 键，默认显示光学识别结果图",
    )
    parser.add_argument("--topic", type=str, help="直接指定 MQTT topic，优先级高于 topic-key")
    parser.add_argument("--window-name", type=str, default="mqtt-image-viewer", help="OpenCV 窗口名")
    parser.add_argument("--run-seconds", type=float, default=0.0, help="运行时长，0 表示持续运行")
    parser.add_argument(
        "--save_video",
        "--save-video",
        nargs="?",
        const="auto",
        default=None,
        help="保存订阅到的图像流到本地视频，可选传入输出路径",
    )
    parser.add_argument("--no-preview", action="store_true", help="仅保存不显示窗口")
    return parser


def _resolve_video_path(raw_path: str, topic: str) -> Path:
    if raw_path == "auto":
        directory = Path("runs") / "topic_videos"
        safe_topic = topic.replace("/", "_").replace("\\", "_").strip("_")
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        return directory / f"{safe_topic}_{stamp}.mp4"
    target = Path(raw_path)
    if target.suffix == "":
        return target.with_suffix(".mp4")
    return target


def _resolve_topic(args: argparse.Namespace, config: Any) -> str:
    if args.topic:
        return args.topic
    publish = config.topics.publish
    subscribe = config.topics.subscribe
    if args.topic_key in publish:
        return publish[args.topic_key]
    if args.topic_key in subscribe:
        return subscribe[args.topic_key]
    raise KeyError(f"未找到 topic 键: {args.topic_key}")


def _build_status_frame(*, topic: str, message: str, width: int = 960, height: int = 540) -> Any:
    frame = np.zeros((height, width, 3), dtype=np.uint8)
    lines = [
        "MQTT Image Viewer",
        f"topic: {topic}",
        message,
        "Press q to quit",
    ]
    for index, line in enumerate(lines):
        y = 80 + (index * 70)
        cv2.putText(
            frame,
            line,
            (40, y),
            cv2.FONT_HERSHEY_SIMPLEX,
            1.0,
            (0, 255, 0),
            2,
            cv2.LINE_AA,
        )
    return frame


def _run_viewer(args: argparse.Namespace) -> int:
    if cv2 is None or np is None:
        logging.error("OpenCV 或 NumPy 不可用，请先安装 opencv-python")
        return 2
    try:
        config = load_app_config()
    except ConfigError as error:
        logging.error("配置加载失败: %s", error)
        return 2
    try:
        topic = _resolve_topic(args, config)
    except KeyError as error:
        logging.error(str(error))
        return 2

    connected = threading.Event()
    latest_lock = threading.Lock()
    latest_payload: bytes | None = None
    received_count = 0
    last_shape: tuple[int, int] | None = None
    video_writer = None
    video_path: Path | None = None
    saved_count = 0
    decode_fail_count = 0

    client = build_mqtt_client(
        config.mqtt,
        client_suffix="image-viewer",
        connected=connected,
        logger=logging.getLogger("image_viewer.mqtt"),
    )

    def _on_message(mqtt_client: mqtt.Client, userdata: object, msg: mqtt.MQTTMessage) -> None:
        nonlocal latest_payload, received_count
        with latest_lock:
            latest_payload = bytes(msg.payload)
            received_count += 1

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
        if args.save_video:
            video_path = _resolve_video_path(str(args.save_video), topic)
            video_path.parent.mkdir(parents=True, exist_ok=True)
            logging.info("启用话题视频保存: %s", video_path.resolve())
        if args.no_preview:
            logging.info("开始订阅图像话题(无预览): %s", topic)
        else:
            logging.info("开始显示图像话题: %s", topic)
            cv2.namedWindow(args.window_name, cv2.WINDOW_NORMAL)
            cv2.imshow(
                args.window_name,
                _build_status_frame(topic=topic, message="waiting for image frames..."),
            )

        deadline = time.monotonic() + args.run_seconds if args.run_seconds > 0 else None
        shown_count = 0
        last_waiting_refresh = 0.0

        while True:
            payload = None
            with latest_lock:
                if latest_payload is not None:
                    payload = latest_payload
                    latest_payload = None
            if payload is not None:
                image_array = np.frombuffer(payload, dtype=np.uint8)
                frame = cv2.imdecode(image_array, cv2.IMREAD_COLOR)
                if frame is None:
                    decode_fail_count += 1
                    logging.warning("收到的 payload 不是可解码图像")
                else:
                    if video_path is not None and video_writer is None:
                        height, width = frame.shape[0], frame.shape[1]
                        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
                        video_writer = cv2.VideoWriter(str(video_path), fourcc, 10.0, (width, height))
                        if not video_writer.isOpened():
                            logging.error("视频写入器打开失败: %s", video_path)
                            video_writer.release()
                            video_writer = None
                            video_path = None
                    if video_writer is not None:
                        video_writer.write(frame)
                        saved_count += 1
                    if not args.no_preview:
                        cv2.imshow(args.window_name, frame)
                    shown_count += 1
                    last_shape = (frame.shape[1], frame.shape[0])
            elif shown_count == 0 and not args.no_preview:
                now = time.monotonic()
                if now - last_waiting_refresh >= 1.0:
                    cv2.imshow(
                        args.window_name,
                        _build_status_frame(
                            topic=topic,
                            message=f"waiting for image frames... received={received_count}",
                        ),
                    )
                    last_waiting_refresh = now
            if args.no_preview:
                time.sleep(0.03)
            else:
                key = cv2.waitKey(30) & 0xFF
                if key == ord("q"):
                    logging.info("收到退出指令，停止显示")
                    break
            if deadline is not None and time.monotonic() >= deadline:
                break
        if last_shape is None:
            logging.info("订阅结束，未收到可解码图像")
        else:
            logging.info(
                "订阅结束，收到帧数=%s 显示帧数=%s 保存帧数=%s 解码失败=%s 最后分辨率=%sx%s",
                received_count,
                shown_count,
                saved_count,
                decode_fail_count,
                last_shape[0],
                last_shape[1],
            )
        if video_path is not None:
            logging.info("视频保存完成: %s", video_path.resolve())
        return 0
    finally:
        if video_writer is not None:
            video_writer.release()
        cv2.destroyAllWindows()
        client.loop_stop()
        client.disconnect()


def main() -> None:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    parser = _build_parser()
    args = parser.parse_args()
    try:
        code = _run_viewer(args)
    except KeyboardInterrupt:
        logging.info("已手动停止图像显示")
        code = 0
    raise SystemExit(code)


if __name__ == "__main__":
    main()
