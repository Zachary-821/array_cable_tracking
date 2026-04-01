"""Paho MQTT 与 asyncio 之间的异步适配层。"""

from __future__ import annotations

import asyncio
import concurrent.futures
import logging
from collections.abc import Awaitable, Callable

import paho.mqtt.client as mqtt

from array_cable_tracking.config.models import MqttClientConfig

MessageCallback = Callable[[str, bytes], Awaitable[None]]


class PahoMqttAsyncAdapter:
    def __init__(self, config: MqttClientConfig, loop: asyncio.AbstractEventLoop) -> None:
        self._config = config
        self._loop = loop
        self._logger = logging.getLogger(self.__class__.__name__)
        self._message_callback: MessageCallback | None = None
        self._client = mqtt.Client(
            mqtt.CallbackAPIVersion.VERSION2,
            client_id=config.client_id,
            clean_session=config.clean_session,
        )
        if config.username:
            self._client.username_pw_set(config.username, config.password)
        self._client.on_connect = self._on_connect
        self._client.on_message = self._on_message
        self._connected = asyncio.Event()

    async def connect(self) -> None:
        self._client.connect(self._config.host, self._config.port, self._config.keepalive)
        self._client.loop_start()
        await asyncio.wait_for(self._connected.wait(), timeout=5)

    async def disconnect(self) -> None:
        self._client.loop_stop()
        self._client.disconnect()

    async def subscribe_many(self, topics: list[str]) -> None:
        for topic in topics:
            result, _ = self._client.subscribe(topic, qos=self._config.qos)
            if result != mqtt.MQTT_ERR_SUCCESS:
                raise ConnectionError(f"订阅失败: {topic}, code={result}")

    async def publish(self, topic: str, payload: bytes) -> None:
        info = self._client.publish(topic, payload, qos=self._config.qos)
        if info.rc != mqtt.MQTT_ERR_SUCCESS:
            raise ConnectionError(f"发布失败: {topic}, code={info.rc}")

    def set_message_callback(self, callback: MessageCallback) -> None:
        self._message_callback = callback

    def _on_connect(self, client: mqtt.Client, userdata: object, flags: dict, reason_code: int, properties: object) -> None:
        if reason_code == 0:
            self._connected.set()
            self._logger.info("MQTT 已连接: %s:%s", self._config.host, self._config.port)
            return
        self._logger.error("MQTT 连接失败: code=%s", reason_code)

    def _on_message(self, client: mqtt.Client, userdata: object, msg: mqtt.MQTTMessage) -> None:
        if not self._message_callback:
            return
        future = asyncio.run_coroutine_threadsafe(self._message_callback(msg.topic, msg.payload), self._loop)
        future.add_done_callback(lambda f, topic=msg.topic: self._handle_callback_result(f, topic=topic))

    def _handle_callback_result(self, future: concurrent.futures.Future[None], *, topic: str) -> None:
        try:
            future.result()
        except Exception as error:
            self._logger.error(
                "MQTT 消息回调执行失败: topic=%s error=%s",
                topic,
                error,
                exc_info=(type(error), error, error.__traceback__),
            )
