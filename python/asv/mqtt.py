"""MQTT 遥测发布。

发布器是可选依赖：未安装 ``paho-mqtt`` 时，仿真仍可运行并记录待发送
payload，便于离线测试。真实联调时安装 paho-mqtt 并传入 broker 地址即可。
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import time
from typing import Any


@dataclass
class MQTTConfig:
    """MQTT 连接与主题配置。"""

    host: str | None = None
    port: int = 1883
    client_id: str = "asv-simulator"
    vessel_id: str = "asv-mini-001"
    keepalive: int = 30
    qos: int = 0
    retain: bool = False
    topic_prefix: str = "asv"
    publish_period_s: float = 0.1
    dry_run: bool = False


class MQTTPublisher:
    """发布船舶状态和控制输入。

    主题：
    - ``asv/{vessel_id}/state``：每个发布周期的船舶状态。
    - ``asv/{vessel_id}/control``：同一时刻控制输入、舵角、rpm、误差。
    - ``asv/{vessel_id}/status``：启动、结束和异常状态。
    """

    def __init__(self, config: MQTTConfig | None = None) -> None:
        self.config = config or MQTTConfig()
        self.client: Any | None = None
        self.connected = False
        self.messages: list[tuple[str, dict[str, Any]]] = []

    def connect(self) -> None:
        """连接 broker；host 为空或 dry_run 时只记录消息不联网。"""

        if self.config.dry_run or not self.config.host:
            return
        try:
            import paho.mqtt.client as mqtt  # type: ignore[import-not-found]
        except ModuleNotFoundError:
            self.publish_status("paho-mqtt 未安装，已切换为离线记录模式。", level="warning")
            self.config.dry_run = True
            return

        self.client = mqtt.Client(client_id=self.config.client_id)
        self.client.connect(self.config.host, self.config.port, self.config.keepalive)
        self.client.loop_start()
        self.connected = True
        self.publish_status("mqtt connected")

    def close(self) -> None:
        self.publish_status("simulation stopped")
        if self.client is not None and self.connected:
            self.client.loop_stop()
            self.client.disconnect()
        self.connected = False

    def publish_status(self, message: str, level: str = "info") -> None:
        self.publish(
            "status",
            {
                "level": level,
                "message": message,
                "timestamp": time.time(),
                "vessel_id": self.config.vessel_id,
            },
        )

    def publish_state(self, payload: dict[str, Any]) -> None:
        self.publish("state", payload)

    def publish_control(self, payload: dict[str, Any]) -> None:
        self.publish("control", payload)

    def publish(self, suffix: str, payload: dict[str, Any]) -> None:
        topic = f"{self.config.topic_prefix}/{self.config.vessel_id}/{suffix}"
        self.messages.append((topic, payload))
        if self.client is None or self.config.dry_run or not self.connected:
            return
        self.client.publish(
            topic,
            json.dumps(payload, ensure_ascii=False, separators=(",", ":")),
            qos=self.config.qos,
            retain=self.config.retain,
        )
