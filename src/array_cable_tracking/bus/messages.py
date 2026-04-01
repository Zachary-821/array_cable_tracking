"""总线消息结构定义，统一消息字段与时间戳。"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone


@dataclass(slots=True)
class BusMessage:
    source: str
    topic: str
    payload: bytes
    received_at: datetime

    @classmethod
    def create(cls, source: str, topic: str, payload: bytes) -> "BusMessage":
        return cls(
            source=source,
            topic=topic,
            payload=payload,
            received_at=datetime.now(timezone.utc),
        )
