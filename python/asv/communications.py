"""Telemetry transport abstraction for ASV simulation outputs."""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import socket
import time
from typing import Any, Protocol

from .mqtt import MQTTConfig, MQTTPublisher


class TelemetryPublisher(Protocol):
    """Common interface for telemetry transports."""

    messages: list[tuple[str, dict[str, Any]]]

    def connect(self) -> None:
        """Open network resources if the transport is enabled."""

    def close(self) -> None:
        """Close network resources."""

    def publish_status(self, message: str, level: str = "info") -> None:
        """Publish simulator status."""

    def publish_state(self, payload: dict[str, Any]) -> None:
        """Publish vessel state telemetry."""

    def publish_control(self, payload: dict[str, Any]) -> None:
        """Publish control telemetry."""

    def publish(self, suffix: str, payload: dict[str, Any]) -> None:
        """Publish an arbitrary telemetry payload."""


@dataclass
class UDPConfig:
    """UDP telemetry output for low-latency simulator or HIL integration."""

    enabled: bool = False
    host: str | None = None
    port: int = 9000
    vessel_id: str = "asv-mini-001"
    topic_prefix: str = "asv"
    dry_run: bool = False


@dataclass
class DDSConfig:
    """DDS telemetry output.

    The backend uses ``cyclonedds`` when it is installed. Without it, the
    publisher falls back to dry-run recording so the simulator remains usable.
    """

    enabled: bool = False
    domain_id: int = 0
    topic_prefix: str = "asv"
    vessel_id: str = "asv-mini-001"
    dry_run: bool = False


@dataclass
class TelemetryConfig:
    """All telemetry transport settings."""

    mqtt: MQTTConfig = field(default_factory=MQTTConfig)
    udp: UDPConfig = field(default_factory=UDPConfig)
    dds: DDSConfig = field(default_factory=DDSConfig)


class UDPTransportPublisher:
    """Publish JSON telemetry datagrams over UDP."""

    def __init__(self, config: UDPConfig | None = None) -> None:
        self.config = config or UDPConfig()
        self.socket: socket.socket | None = None
        self.messages: list[tuple[str, dict[str, Any]]] = []

    def connect(self) -> None:
        if not self.config.enabled or self.config.dry_run or not self.config.host:
            return
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.publish_status("udp telemetry ready")

    def close(self) -> None:
        self.publish_status("simulation stopped")
        if self.socket is not None:
            self.socket.close()
            self.socket = None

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
        if self.socket is None or self.config.dry_run or not self.config.host:
            return
        packet = {
            "topic": topic,
            "payload": payload,
            "timestamp": time.time(),
        }
        data = json.dumps(packet, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
        self.socket.sendto(data, (self.config.host, self.config.port))


class DDSTransportPublisher:
    """Publish telemetry through DDS when an optional DDS runtime is present."""

    def __init__(self, config: DDSConfig | None = None) -> None:
        self.config = config or DDSConfig()
        self.messages: list[tuple[str, dict[str, Any]]] = []
        self.participant: Any | None = None
        self.writer: Any | None = None
        self.sample_type: Any | None = None
        self.connected = False

    def connect(self) -> None:
        if not self.config.enabled or self.config.dry_run:
            return
        try:
            from dataclasses import dataclass as idl_dataclass

            from cyclonedds.domain import DomainParticipant  # type: ignore[import-not-found]
            from cyclonedds.idl import IdlStruct  # type: ignore[import-not-found]
            from cyclonedds.pub import DataWriter, Publisher  # type: ignore[import-not-found]
            from cyclonedds.topic import Topic  # type: ignore[import-not-found]
        except ModuleNotFoundError:
            self.config.dry_run = True
            self.publish_status("cyclonedds 未安装，DDS 已切换为离线记录模式。", level="warning")
            return

        @idl_dataclass
        class TelemetrySample(IdlStruct):  # type: ignore[misc, valid-type]
            topic: str
            payload_json: str
            timestamp: float

        self.sample_type = TelemetrySample
        self.participant = DomainParticipant(self.config.domain_id)
        topic_name = f"{self.config.topic_prefix}_{self.config.vessel_id}_telemetry"
        topic = Topic(self.participant, topic_name, TelemetrySample)
        self.writer = DataWriter(Publisher(self.participant), topic)
        self.connected = True
        self.publish_status("dds telemetry ready")

    def close(self) -> None:
        self.publish_status("simulation stopped")
        self.connected = False
        self.writer = None
        self.participant = None
        self.sample_type = None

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
        if not self.connected or self.config.dry_run or self.writer is None or self.sample_type is None:
            return
        payload_json = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        self.writer.write(self.sample_type(topic=topic, payload_json=payload_json, timestamp=time.time()))


class CompositePublisher:
    """Fan out telemetry to multiple transports."""

    def __init__(self, publishers: list[TelemetryPublisher]) -> None:
        self.publishers = publishers

    @property
    def messages(self) -> list[tuple[str, dict[str, Any]]]:
        combined: list[tuple[str, dict[str, Any]]] = []
        for publisher in self.publishers:
            combined.extend(publisher.messages)
        return combined

    def connect(self) -> None:
        for publisher in self.publishers:
            publisher.connect()

    def close(self) -> None:
        for publisher in self.publishers:
            publisher.close()

    def publish_status(self, message: str, level: str = "info") -> None:
        for publisher in self.publishers:
            publisher.publish_status(message, level=level)

    def publish_state(self, payload: dict[str, Any]) -> None:
        for publisher in self.publishers:
            publisher.publish_state(payload)

    def publish_control(self, payload: dict[str, Any]) -> None:
        for publisher in self.publishers:
            publisher.publish_control(payload)

    def publish(self, suffix: str, payload: dict[str, Any]) -> None:
        for publisher in self.publishers:
            publisher.publish(suffix, payload)


def build_telemetry_publisher(config: TelemetryConfig) -> TelemetryPublisher:
    """Create the configured telemetry publisher stack."""

    publishers: list[TelemetryPublisher] = [MQTTPublisher(config.mqtt)]
    if config.udp.enabled:
        publishers.append(UDPTransportPublisher(config.udp))
    if config.dds.enabled:
        publishers.append(DDSTransportPublisher(config.dds))
    if len(publishers) == 1:
        return publishers[0]
    return CompositePublisher(publishers)
