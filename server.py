"""HTTP/JSON server that keeps the rail servo on and accepts commands.

Endpoints (JSON bodies are optional unless noted):
    GET  /status
    POST /enable
    POST /disable
    POST /reset
    POST /stop
    POST /home   {"method", "fast", "slow", "accel", "wait"}
    POST /move   {"position" (required), "velocity", "accel", "relative",
                  "no_limit", "wait"}

``wait`` defaults to true: the response is sent when the motion finishes.
With ``"wait": false`` the motion runs in the background and its progress is
read from /status (``moving``, ``last_error``).
"""

import json
import logging
import threading
from collections.abc import Callable
from dataclasses import asdict
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from erme_drive import DriveError
from rail import (
    DEFAULT_ACCEL_MM_S2,
    DEFAULT_HOMING_FAST_MM_S,
    DEFAULT_HOMING_SLOW_MM_S,
    DEFAULT_VELOCITY_MM_S,
    HOMING_METHOD_HOME_SWITCH_NEGATIVE,
    LinearRail,
    RailBusyError,
)

DEFAULT_HOST = "127.0.0.1"
DEFAULT_PORT = 8000
MAX_BODY_BYTES = 4096

logger = logging.getLogger(__name__)

JsonDict = dict[str, object]


class BadRequest(ValueError):
    """Raised for malformed requests."""


def _number(body: JsonDict, key: str, default: float | None = None) -> float:
    value = body.get(key, default)
    if value is None:
        raise BadRequest(f"'{key}' is required")
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise BadRequest(f"'{key}' must be a number")
    return float(value)


def _flag(body: JsonDict, key: str, default: bool) -> bool:
    value = body.get(key, default)
    if not isinstance(value, bool):
        raise BadRequest(f"'{key}' must be true or false")
    return value


def make_handler(rail: LinearRail) -> type[BaseHTTPRequestHandler]:
    """Builds a request handler class bound to ``rail``.

    Args:
        rail: A connected rail.

    Returns:
        A handler class for :class:`ThreadingHTTPServer`.
    """

    def run_motion(action: Callable[[], None], wait: bool) -> JsonDict:
        if wait:
            action()
            return {"ok": True}

        def background() -> None:
            try:
                action()
            except (DriveError, ValueError) as exc:
                logger.warning("Background motion failed: %s", exc)

        threading.Thread(target=background, daemon=True).start()
        return {"ok": True, "started": True}

    def home(body: JsonDict) -> JsonDict:
        method = int(
            _number(body, "method", HOMING_METHOD_HOME_SWITCH_NEGATIVE)
        )
        fast = _number(body, "fast", DEFAULT_HOMING_FAST_MM_S)
        slow = _number(body, "slow", DEFAULT_HOMING_SLOW_MM_S)
        accel = _number(body, "accel", DEFAULT_ACCEL_MM_S2)
        return run_motion(
            lambda: rail.home(method, fast, slow, accel),
            _flag(body, "wait", True),
        )

    def move(body: JsonDict) -> JsonDict:
        position = _number(body, "position")
        velocity = _number(body, "velocity", DEFAULT_VELOCITY_MM_S)
        accel = _number(body, "accel", DEFAULT_ACCEL_MM_S2)
        relative = _flag(body, "relative", False)
        check_limits = not _flag(body, "no_limit", False)
        return run_motion(
            lambda: rail.move(
                position, velocity, accel, relative, check_limits
            ),
            _flag(body, "wait", True),
        )

    def simple(action: Callable[[], None]) -> Callable[[JsonDict], JsonDict]:
        def handle(_body: JsonDict) -> JsonDict:
            action()
            return {"ok": True}

        return handle

    post_routes: dict[str, Callable[[JsonDict], JsonDict]] = {
        "/enable": simple(rail.enable),
        "/disable": simple(rail.disable),
        "/reset": simple(rail.reset),
        "/stop": simple(rail.stop),
        "/home": home,
        "/move": move,
    }

    class RailHandler(BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            if self.path != "/status":
                self._send(HTTPStatus.NOT_FOUND, {"error": "not found"})
                return
            self._send(HTTPStatus.OK, asdict(rail.status()))

        def do_POST(self) -> None:
            route = post_routes.get(self.path)
            if route is None:
                self._send(HTTPStatus.NOT_FOUND, {"error": "not found"})
                return
            try:
                result = route(self._read_body())
            except BadRequest as exc:
                self._send(HTTPStatus.BAD_REQUEST, {"error": str(exc)})
            except RailBusyError as exc:
                self._send(HTTPStatus.CONFLICT, {"error": str(exc)})
            except ValueError as exc:
                self._send(HTTPStatus.BAD_REQUEST, {"error": str(exc)})
            except DriveError as exc:
                self._send(
                    HTTPStatus.INTERNAL_SERVER_ERROR, {"error": str(exc)}
                )
            else:
                self._send(HTTPStatus.OK, result)

        def _read_body(self) -> JsonDict:
            length = int(self.headers.get("Content-Length") or 0)
            if length > MAX_BODY_BYTES:
                raise BadRequest("request body too large")
            if length == 0:
                return {}
            try:
                body = json.loads(self.rfile.read(length))
            except json.JSONDecodeError as exc:
                raise BadRequest(f"invalid JSON: {exc}") from exc
            if not isinstance(body, dict):
                raise BadRequest("JSON body must be an object")
            return body

        def _send(self, status: HTTPStatus, payload: JsonDict) -> None:
            data = json.dumps(payload).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

    return RailHandler


def serve(rail: LinearRail, host: str, port: int) -> None:
    """Connects the rail and serves requests until interrupted (Ctrl+C).

    The servo is turned off when the server stops, which frees the rail.

    Args:
        rail: An unconnected rail.
        host: Address to bind. Use 127.0.0.1 to allow local clients only.
        port: TCP port.
    """
    with rail:
        server = ThreadingHTTPServer((host, port), make_handler(rail))
        logger.info("Serving on http://%s:%d (Ctrl+C to stop)", host, port)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            logger.info("Stopping server")
        finally:
            server.server_close()
            if rail.status().moving:
                rail.stop()
