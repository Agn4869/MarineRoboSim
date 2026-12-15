"""JSON-RPC control interface for the ASV simulator."""

from __future__ import annotations

from dataclasses import dataclass
import json
import socketserver
import threading
from typing import Any, Protocol


@dataclass
class RPCConfig:
    """TCP JSON-RPC control server settings."""

    enabled: bool = False
    host: str = "127.0.0.1"
    port: int = 8765


class RPCController(Protocol):
    """Object that can handle simulator control RPC calls."""

    def handle_rpc(self, method: str, params: dict[str, Any] | None = None) -> Any:
        """Handle a JSON-RPC method."""


class _RPCRequestHandler(socketserver.StreamRequestHandler):
    def handle(self) -> None:
        for raw_line in self.rfile:
            response = self._handle_line(raw_line)
            self.wfile.write((json.dumps(response, ensure_ascii=False) + "\n").encode("utf-8"))

    def _handle_line(self, raw_line: bytes) -> dict[str, Any]:
        request_id: Any = None
        try:
            request = json.loads(raw_line.decode("utf-8"))
            request_id = request.get("id")
            method = request["method"]
            params = request.get("params") or {}
            result = self.server.controller.handle_rpc(method, params)  # type: ignore[attr-defined]
            return {"jsonrpc": "2.0", "id": request_id, "result": result}
        except Exception as exc:  # noqa: BLE001 - RPC boundary must serialize failures.
            return {
                "jsonrpc": "2.0",
                "id": request_id,
                "error": {
                    "code": -32000,
                    "message": str(exc),
                    "type": exc.__class__.__name__,
                },
            }


class _ThreadingTCPServer(socketserver.ThreadingMixIn, socketserver.TCPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, server_address: tuple[str, int], controller: RPCController) -> None:
        self.controller = controller
        super().__init__(server_address, _RPCRequestHandler)


class SimulationControlRPCServer:
    """Small TCP JSON-RPC server for runtime simulator control."""

    def __init__(self, config: RPCConfig | None, controller: RPCController) -> None:
        self.config = config or RPCConfig()
        self.controller = controller
        self.server: _ThreadingTCPServer | None = None
        self.thread: threading.Thread | None = None

    @property
    def address(self) -> tuple[str, int] | None:
        if self.server is None:
            return None
        host, port = self.server.server_address
        return str(host), int(port)

    def start(self) -> None:
        if not self.config.enabled:
            return
        self.server = _ThreadingTCPServer((self.config.host, self.config.port), self.controller)
        self.thread = threading.Thread(target=self.server.serve_forever, name="asv-rpc", daemon=True)
        self.thread.start()

    def close(self) -> None:
        if self.server is None:
            return
        self.server.shutdown()
        self.server.server_close()
        if self.thread is not None:
            self.thread.join(timeout=1.0)
        self.server = None
        self.thread = None
