"""异步消息流水线，实现队列缓冲与多 worker 并发处理。"""

from __future__ import annotations

import asyncio
import logging
from collections.abc import Awaitable, Callable

from .messages import BusMessage

MessageHandler = Callable[[BusMessage], Awaitable[None]]


class AsyncMessagePipeline:
    def __init__(
        self,
        *,
        queue_maxsize: int,
        worker_count: int,
        drop_oldest_when_full: bool,
        poll_timeout_sec: float,
    ) -> None:
        self._queue: asyncio.Queue[BusMessage] = asyncio.Queue(maxsize=queue_maxsize)
        self._worker_count = worker_count
        self._drop_oldest_when_full = drop_oldest_when_full
        self._poll_timeout_sec = poll_timeout_sec
        self._workers: list[asyncio.Task[None]] = []
        self._logger = logging.getLogger(self.__class__.__name__)

    async def start(self, handler: MessageHandler) -> None:
        if self._workers:
            return
        for index in range(self._worker_count):
            task = asyncio.create_task(self._worker(handler, index), name=f"pipeline-worker-{index}")
            self._workers.append(task)

    async def stop(self) -> None:
        for task in self._workers:
            task.cancel()
        for task in self._workers:
            try:
                await task
            except asyncio.CancelledError:
                pass
        self._workers.clear()

    async def publish(self, message: BusMessage) -> None:
        if self._queue.full() and self._drop_oldest_when_full:
            dropped = self._queue.get_nowait()
            self._queue.task_done()
            self._logger.warning("队列已满，丢弃最旧消息: %s", dropped.topic)
        await self._queue.put(message)

    async def _worker(self, handler: MessageHandler, worker_index: int) -> None:
        while True:
            try:
                message = await asyncio.wait_for(self._queue.get(), timeout=self._poll_timeout_sec)
            except asyncio.TimeoutError:
                continue
            try:
                await handler(message)
            except Exception:
                self._logger.exception("worker-%s 处理消息失败: %s", worker_index, message.topic)
            finally:
                self._queue.task_done()
