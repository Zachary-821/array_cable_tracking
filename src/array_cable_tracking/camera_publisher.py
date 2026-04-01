"""摄像头采集与 MQTT 发布工具，用于联调输入图像流。"""

from __future__ import annotations

import argparse
import logging
import threading
import time

from array_cable_tracking.common import build_mqtt_client, cv2, open_camera
from array_cable_tracking.config.loader import ConfigError, load_app_config


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="本机摄像头 MQTT 发布测试工具")
    parser.add_argument("--camera-index", type=int, default=0, help="本机摄像头编号")
    parser.add_argument("--fps", type=float, default=5.0, help="发送帧率")
    parser.add_argument("--jpeg-quality", type=int, default=85, help="JPEG 压缩质量")
    parser.add_argument("--run-seconds", type=float, default=0.0, help="运行时长，0 表示持续运行")
    parser.add_argument("--topic", type=str, help="覆盖默认相机原始图像话题")
    parser.add_argument("--width", type=int, help="摄像头宽度")
    parser.add_argument("--height", type=int, help="摄像头高度")
    parser.add_argument("--preview", action="store_true", help="显示本地预览窗口，按 q 退出")
    return parser


def _publish_frames(args: argparse.Namespace) -> int:
    if cv2 is None:
        logging.error("OpenCV 不可用，请先安装 opencv-python")
        return 2
    if args.fps <= 0:
        logging.error("fps 必须大于 0")
        return 2
    try:
        config = load_app_config()
    except ConfigError as error:
        logging.error("配置加载失败: %s", error)
        return 2

    topic = args.topic or config.topics.subscribe["camera_raw_image"]
    connected = threading.Event()
    client = build_mqtt_client(
        config.mqtt,
        client_suffix="camera-publisher",
        connected=connected,
        logger=logging.getLogger("camera_publisher.mqtt"),
    )
    capture = None
    try:
        client.connect(config.mqtt.host, config.mqtt.port, config.mqtt.keepalive)
        client.loop_start()
        if not connected.wait(timeout=5):
            logging.error("MQTT 连接超时")
            return 3

        capture = open_camera(args.camera_index, width=args.width, height=args.height)
        deadline = time.monotonic() + args.run_seconds if args.run_seconds > 0 else None
        interval = 1.0 / args.fps
        jpeg_quality = max(1, min(100, int(args.jpeg_quality)))
        sent_count = 0
        last_log_at = 0.0
        read_fail_count = 0
        encode_fail_count = 0
        run_started_at = time.monotonic()

        while True:
            loop_started_at = time.monotonic()
            ok, frame = capture.read()
            if not ok:
                read_fail_count += 1
                logging.warning("读取摄像头帧失败")
                time.sleep(interval)
                continue
            encoded_ok, encoded = cv2.imencode(
                ".jpg",
                frame,
                [int(cv2.IMWRITE_JPEG_QUALITY), jpeg_quality],
            )
            if not encoded_ok:
                encode_fail_count += 1
                logging.warning("JPEG 编码失败")
                time.sleep(interval)
                continue
            info = client.publish(topic, encoded.tobytes(), qos=config.mqtt.qos)
            if info.rc != 0:
                raise ConnectionError(f"发布失败: {topic}, code={info.rc}")

            sent_count += 1
            now = time.monotonic()
            if sent_count == 1 or now - last_log_at >= 5:
                logging.info(
                    "已发送图像帧: count=%s topic=%s resolution=%sx%s",
                    sent_count,
                    topic,
                    frame.shape[1],
                    frame.shape[0],
                )
                last_log_at = now

            if args.preview:
                cv2.imshow("camera-publisher", frame)
                if (cv2.waitKey(1) & 0xFF) == ord("q"):
                    logging.info("收到退出指令，停止发布")
                    break

            if deadline is not None and now >= deadline:
                break

            remaining = interval - (time.monotonic() - loop_started_at)
            if remaining > 0:
                time.sleep(remaining)
        run_duration = max(1e-6, time.monotonic() - run_started_at)
        publish_fps = sent_count / run_duration
        logging.info(
            "发布结束: 总发送=%s 读取失败=%s 编码失败=%s 平均发送FPS=%.2f 运行时长=%.2fs",
            sent_count,
            read_fail_count,
            encode_fail_count,
            publish_fps,
            run_duration,
        )
        return 0
    finally:
        if capture is not None:
            capture.release()
        if cv2 is not None:
            cv2.destroyAllWindows()
        client.loop_stop()
        client.disconnect()


def main() -> None:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    parser = _build_parser()
    args = parser.parse_args()
    try:
        code = _publish_frames(args)
    except KeyboardInterrupt:
        logging.info("已手动停止摄像头发布")
        code = 0
    raise SystemExit(code)


if __name__ == "__main__":
    main()
