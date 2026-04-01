"""通用 MQTT 客户端构建函数。"""

from __future__ import annotations

import logging
import threading
from typing import Any

import paho.mqtt.client as mqtt

from array_cable_tracking.config.models import MqttClientConfig


def build_mqtt_client(
    config: MqttClientConfig,
    *,
    client_suffix: str,
    connected: threading.Event | None = None,
    logger: logging.Logger | None = None,
) -> mqtt.Client:
    mqtt_logger = logger or logging.getLogger("mqtt")
    client = mqtt.Client(
        mqtt.CallbackAPIVersion.VERSION2,
        client_id=f"{config.client_id}-{client_suffix}",
        clean_session=config.clean_session,
    )
    if config.username:
        client.username_pw_set(config.username, config.password)

    def _on_connect(
        mqtt_client: mqtt.Client,
        userdata: object,
        flags: dict[str, Any],
        reason_code: int,
        properties: object,
    ) -> None:
        if reason_code == 0:
            if connected is not None:
                connected.set()
            mqtt_logger.info("MQTT 已连接: %s:%s", config.host, config.port)
            return
        mqtt_logger.error("MQTT 连接失败: code=%s", reason_code)

    client.on_connect = _on_connect
    return client
