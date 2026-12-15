"""Minimal stdlib HTTP JSON command server for RPi coordinator control."""

from __future__ import annotations

import json
import threading
from collections.abc import Callable
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

__all__ = ["CommandServer"]
_MAX_BODY_BYTES = 8192


def _reject_constant(val: str) -> Any:
    raise ValueError(f"Non-finite JSON constant: {val}")


class _ReuseThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


class CommandServer:
    """Thread-safe HTTP JSON server exposing GET /status and POST /cmd."""

    def __init__(
        self,
        bind_ip: str,
        port: int,
        status_fn: Callable[[], dict[str, Any]],
        cmd_fn: Callable[[str, dict[str, Any]], tuple[bool, str, str, dict[str, Any]]],
    ) -> None:
        self._bind_ip, self._port = bind_ip, int(port)
        self._status_fn, self._cmd_fn = status_fn, cmd_fn
        self._lock = threading.Lock()
        self._server: _ReuseThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None

    @property
    def bound_port(self) -> int:
        with self._lock:
            return int(self._server.server_address[1]) if self._server is not None else self._port

    def start(self) -> None:
        with self._lock:
            if self._server is not None:
                return
            status_fn, cmd_fn = self._status_fn, self._cmd_fn

            class _Handler(BaseHTTPRequestHandler):
                def log_message(self, format: str, *args: Any) -> None:
                    return

                def _cors(self) -> None:
                    self.send_header("Access-Control-Allow-Origin", "*")
                    self.send_header("Access-Control-Allow-Headers", "Content-Type")
                    self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")

                def _json(self, code: int, payload: dict[str, Any]) -> None:
                    body = json.dumps(payload, allow_nan=False).encode("utf-8")
                    self.send_response(code)
                    self._cors()
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)

                def _err(self, http_code: int, err_code: str, msg: str) -> None:
                    self._json(http_code, {"ok": False, "code": err_code, "message": msg})

                def do_OPTIONS(self) -> None:
                    self.send_response(204)
                    self._cors()
                    self.send_header("Content-Length", "0")
                    self.end_headers()

                def do_GET(self) -> None:
                    if self.path.split("?", 1)[0] != "/status":
                        return self._err(404, "NOT_FOUND", "Not found")
                    try:
                        self._json(200, status_fn())
                    except Exception as exc:
                        self._err(500, "INTERNAL_ERROR", str(exc))

                def do_POST(self) -> None:
                    if self.path.split("?", 1)[0] != "/cmd":
                        return self._err(404, "NOT_FOUND", "Not found")
                    try:
                        length = int(self.headers.get("Content-Length", "0"))
                        if length < 0 or length > _MAX_BODY_BYTES:
                            return self._err(400, "BAD_REQUEST", "Body size out of bounds")
                        raw = self.rfile.read(length) if length > 0 else b""
                        data = json.loads(raw.decode("utf-8"), parse_constant=_reject_constant)
                    except (UnicodeDecodeError, ValueError) as exc:
                        return self._err(400, "BAD_REQUEST", f"Invalid JSON: {exc}")
                    if not isinstance(data, dict):
                        return self._err(400, "BAD_REQUEST", "JSON body must be an object")
                    cmd, params = data.get("cmd"), data.get("params", {})
                    if not isinstance(cmd, str) or not cmd.strip() or not isinstance(params, dict):
                        return self._err(400, "BAD_REQUEST", "Expected non-empty 'cmd' str and 'params' dict")
                    try:
                        ok, code, msg, status = cmd_fn(cmd.strip(), params)
                    except Exception as exc:
                        return self._err(500, "INTERNAL_ERROR", str(exc))
                    self._json(200, {"ok": bool(ok), "code": str(code), "message": str(msg), "status": status})

            self._server = _ReuseThreadingHTTPServer((self._bind_ip, self._port), _Handler)
            self._thread = threading.Thread(target=self._server.serve_forever, name="CommandServer", daemon=True)
            self._thread.start()

    def close(self) -> None:
        with self._lock:
            server, self._server = self._server, None
            thread, self._thread = self._thread, None
        if server is not None:
            server.shutdown()
            server.server_close()
        if thread is not None:
            thread.join(timeout=2.0)
