"""Platform telemetry for the ROS 2 metrics bridge.

A publish-only MQTT 3.1.1 client (QoS 0) and the Teknoir ``Metrics`` V1
document builder.  Standard library only (json, math, re, socket, threading,
time), so it is unit-testable without ROS and does not need paho-mqtt, which
the bridge image does not ship.
"""

from __future__ import annotations

import json
import math
import re
import socket
import threading
import time

METRIC_ID_RE = re.compile(r"^[a-zA-Z_:][a-zA-Z0-9_:]*$")
RESERVED_LABELS = frozenset({"app", "job", "instance", "device_id", "teknoir_org_plugin"})
# Label values: only these characters survive; anything else becomes "_".
LABEL_VALUE_INVALID_RE = re.compile(r"[^A-Za-z0-9_.:/-]")

MAX_REMAINING_LENGTH = 268435455  # 0xFF 0xFF 0xFF 0x7F

# GPS degrees keep their full precision; 6 decimals is about 0.1 m.
VALUE_DECIMALS = 6


# -----------------------------------------------------------------------------
# MQTT 3.1.1 (publish only)
# -----------------------------------------------------------------------------
def encode_remaining_length(n: int) -> bytes:
    """MQTT variable-length integer (1 to 4 bytes)."""
    n = int(n)
    if n < 0 or n > MAX_REMAINING_LENGTH:
        raise ValueError(f"remaining length out of range: {n}")
    encoded = bytearray()
    while True:
        digit = n % 128
        n //= 128
        if n > 0:
            digit |= 0x80
        encoded.append(digit)
        if n == 0:
            return bytes(encoded)


def _mqtt_string(value: str) -> bytes:
    """A UTF-8 string with the MQTT 2-byte length prefix."""
    data = value.encode("utf-8")
    if len(data) > 0xFFFF:
        raise ValueError(f"MQTT string longer than 65535 bytes: {len(data)}")
    return len(data).to_bytes(2, "big") + data


def encode_connect(client_id: str, keepalive_s: int = 60) -> bytes:
    """A CONNECT packet: MQTT 3.1.1, clean session, no will, no username/password."""
    keepalive = int(keepalive_s)
    if not 0 <= keepalive <= 0xFFFF:
        raise ValueError(f"keepalive out of range: {keepalive}")
    variable_header = b"\x00\x04MQTT" + b"\x04" + b"\x02" + keepalive.to_bytes(2, "big")
    body = variable_header + _mqtt_string(client_id)
    return b"\x10" + encode_remaining_length(len(body)) + body


def encode_publish(topic: str, payload: bytes) -> bytes:
    """A PUBLISH packet: QoS 0, not retained, no packet identifier."""
    topic_bytes = topic.encode("utf-8")
    if len(topic_bytes) > 0xFFFF:
        raise ValueError(f"topic longer than 65535 bytes: {len(topic_bytes)}")
    body = len(topic_bytes).to_bytes(2, "big") + topic_bytes + bytes(payload)
    return b"\x30" + encode_remaining_length(len(body)) + body


# -----------------------------------------------------------------------------
# Metrics document
# -----------------------------------------------------------------------------
def build_metrics_document(
    rows, labels: dict, name: str = "RosMetrics"
) -> bytes:
    """The compact JSON bytes of a ``teknoir.org/v1`` Metrics document.

    ``rows`` are ``(metric_id, extra_labels, value, description)`` tuples, the
    same shape the humanoid's ``SimTelemetry`` uses.  Values are rounded to
    :data:`VALUE_DECIMALS` decimals so GPS coordinates keep their precision
    inside the float32 pipeline.  Empty identity labels are omitted, reserved
    label names are rejected and every label value is sanitised to
    ``[A-Za-z0-9_.:/-]``.
    """
    for key in labels:
        if str(key) in RESERVED_LABELS:
            raise ValueError(f"reserved label name: {key}")
    identity = {
        str(key): str(value)
        for key, value in labels.items()
        if value is not None and str(value) != ""
    }

    metrics = []
    for metric_id, extra_labels, value, description in rows:
        if not METRIC_ID_RE.match(str(metric_id)):
            raise ValueError(f"invalid metric id: {metric_id!r}")
        merged = dict(identity)
        for key, extra_value in extra_labels.items():
            if str(key) in RESERVED_LABELS:
                raise ValueError(f"reserved label name: {key}")
            merged[str(key)] = str(extra_value)
        number = float(value)
        if not math.isfinite(number):
            # NaN/inf would make the whole document invalid JSON.
            number = 0.0
        metrics.append(
            {
                "metricId": str(metric_id),
                "description": description,
                "labels": {
                    key: LABEL_VALUE_INVALID_RE.sub("_", label_value)
                    for key, label_value in merged.items()
                },
                "value": round(number, VALUE_DECIMALS),
            }
        )

    document = {
        "apiVersion": "teknoir.org/v1",
        "kind": "Metrics",
        "metadata": {"name": str(name)},
        "spec": {"metrics": metrics},
    }
    return json.dumps(document, separators=(",", ":")).encode("utf-8")


# -----------------------------------------------------------------------------
# Publisher
# -----------------------------------------------------------------------------
def _recv_exact(sock: socket.socket, count: int) -> bytes:
    chunks = []
    remaining = count
    while remaining > 0:
        chunk = sock.recv(remaining)
        if not chunk:
            raise ConnectionError("connection closed while reading the CONNACK")
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


class MetricsPublisher:
    """Publish the newest metrics payload to an MQTT broker from a daemon thread.

    One thread owns the socket: it connects, reads the CONNACK, then publishes
    each new payload :meth:`submit` stores (replacing any payload not sent yet)
    and pings when the broker is idle. Socket errors close the connection and
    retry with an exponential backoff; the payload that failed is dropped.
    """

    keepalive_s = 60

    def __init__(
        self,
        host: str,
        port: int,
        topic: str,
        client_id: str,
        connect_timeout_s: float = 3.0,
        max_backoff_s: float = 30.0,
    ):
        self.host = str(host)
        self.port = int(port)
        self.topic = str(topic)
        self.client_id = str(client_id)
        self.connect_timeout_s = float(connect_timeout_s)
        self.max_backoff_s = float(max_backoff_s)

        self._lock = threading.Lock()
        self._payload = None  # newest payload not sent yet
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._sock: socket.socket | None = None
        self._connected = False
        self._sent = 0
        self._state: bool | None = None  # last logged connection state
        self._connack_ok = False

    # -- API -----------------------------------------------------------------
    @property
    def connected(self) -> bool:
        return self._connected

    @property
    def sent(self) -> int:
        return self._sent

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._run, name="metrics-mqtt", daemon=True)
        self._thread.start()

    def submit(self, payload: bytes) -> None:
        """Store the newest payload; never blocks and never raises."""
        try:
            with self._lock:
                self._payload = bytes(payload)
            self._wake.set()
        except Exception:
            pass

    def close(self) -> None:
        """Stop the thread (join with a 2 s timeout) and close the socket."""
        self._stop.set()
        self._wake.set()
        thread = self._thread
        if thread is not None:
            thread.join(2.0)
            self._thread = None
        self._close_socket()

    # -- internals -----------------------------------------------------------
    def _take_payload(self):
        with self._lock:
            payload = self._payload
            self._payload = None
        return payload

    def _set_connected(self, connected: bool, error=None) -> None:
        """Record the state and log only a change of it."""
        self._connected = connected
        if connected:
            if self._state is not True:
                self._state = True
                print(f"[metrics] connected to {self.host}:{self.port}")
        elif self._state is not False:
            self._state = False
            print(f"[metrics] disconnected: {error}; retrying")

    def _close_socket(self) -> None:
        sock, self._sock = self._sock, None
        if sock is not None:
            try:
                sock.close()
            except Exception:
                pass

    def _drain(self, sock: socket.socket) -> None:
        """Discard anything the broker sent; raise once it has closed the socket."""
        try:
            sock.settimeout(0.0)
            while True:
                data = sock.recv(4096)
                if not data:
                    raise ConnectionError("broker closed the connection")
        except (BlockingIOError, InterruptedError):
            pass
        finally:
            try:
                sock.settimeout(self.connect_timeout_s)
            except OSError:
                pass

    def _run(self) -> None:
        backoff = 1.0
        while not self._stop.is_set():
            self._connack_ok = False
            try:
                self._session()
            except Exception as exc:
                self._set_connected(False, exc)
            finally:
                self._close_socket()
            if self._connack_ok:
                backoff = 1.0  # reset after a successful CONNACK
            if self._stop.is_set():
                break
            if self._stop.wait(backoff):
                break
            backoff = min(backoff * 2.0, self.max_backoff_s)
        self._close_socket()
        self._connected = False

    def _session(self) -> None:
        """Connect and publish until the socket fails or :meth:`close` stops it."""
        sock = socket.create_connection((self.host, self.port), timeout=self.connect_timeout_s)
        self._sock = sock
        sock.settimeout(self.connect_timeout_s)
        sock.sendall(encode_connect(self.client_id, self.keepalive_s))

        connack = _recv_exact(sock, 4)
        if connack[0] != 0x20 or connack[1] != 0x02:
            raise ConnectionError(f"unexpected CONNACK: {connack!r}")
        if connack[3] != 0:
            raise ConnectionError(f"CONNACK refused, return code {connack[3]}")
        self._connack_ok = True
        self._set_connected(True)

        ping_interval = self.keepalive_s / 2.0
        last_send = time.monotonic()
        while not self._stop.is_set():
            payload = self._take_payload()
            if payload is not None:
                sock.sendall(encode_publish(self.topic, payload))
                with self._lock:
                    self._sent += 1
                last_send = time.monotonic()
                self._drain(sock)
                continue

            now = time.monotonic()
            wait = ping_interval - (now - last_send)
            if wait <= 0.0:
                sock.sendall(b"\xc0\x00")  # PINGREQ; the PINGRESP is drained
                last_send = now
                wait = ping_interval
            # Wake up for a new payload, or to ping; never block for long.
            self._wake.wait(min(wait, 0.5))
            self._wake.clear()
            self._drain(sock)
