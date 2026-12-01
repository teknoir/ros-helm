"""Pure, rclpy-free logic for the ROS 2 -> RTSP bridge.

Everything in this module uses the standard library only, so it can be unit
tested without ROS, ffmpeg or numpy installed.
"""

from __future__ import annotations

import re
import threading

# While encoding with -preset/ffmpeg without an explicit keyframe interval the
# stream would only get an IDR at the encoder's default spacing, which hurts
# latency for a fresh RTSP client.  The node derives `keyint` from `fps`.

# An ffmpeg process that has stayed alive this long is considered healthy and
# the restart backoff is reset (see `Backoff.healthy_for`).
HEALTHY_RESET_SECONDS = 30.0

_BITRATE_RE = re.compile(r"^\s*(\d+(?:\.\d+)?)\s*([kKmMgG]?)\s*$")

# SOF markers carrying width/height in the same layout (SOF0/SOF1/SOF2), plus
# the standalone markers that must not be mistaken for segments.
_SOF_MARKERS = (0xC0, 0xC1, 0xC2)


def _double_bitrate(bitrate: str) -> str:
    """Return `bitrate` doubled, keeping the unit suffix ("2M" -> "4M")."""
    match = _BITRATE_RE.match(str(bitrate))
    if not match:
        # Unknown format: let ffmpeg parse it, but still get a usable buffer.
        return str(bitrate)
    value = float(match.group(1)) * 2
    if value == int(value):
        value = int(value)
    return f"{value}{match.group(2)}"


def build_ffmpeg_cmd(
    rtsp_url: str,
    fps: float,
    bitrate: str,
    encoder: str,
    threads: int,
    keyint: int,
    width: int | None = None,
    height: int | None = None,
    preset: str = "veryfast",
) -> list[str]:
    """Build the ffmpeg command that turns a raw MJPEG pipe into RTSP.

    Frames are written to ffmpeg stdin as a plain concatenation of JPEG
    images (`-f image2pipe -c:v mjpeg`), encoded to H.264 and published to
    `rtsp_url` over TCP.

    `preset` and `-tune zerolatency` are only passed to x264; hardware
    encoders such as `h264_nvenc` do not accept them.

    Raises ValueError for out-of-range values and for non-RTSP URLs.
    """
    try:
        fps = float(fps)
    except (TypeError, ValueError):
        raise ValueError(f"fps must be a number, got {fps!r}") from None
    if fps <= 0:
        raise ValueError(f"fps must be > 0, got {fps!r}")

    keyint = int(keyint)
    if keyint < 1:
        raise ValueError(f"keyint must be >= 1, got {keyint!r}")

    threads = int(threads)
    if threads < 1:
        raise ValueError(f"threads must be >= 1, got {threads!r}")

    if not isinstance(rtsp_url, str) or not rtsp_url.startswith(
        ("rtsp://", "rtsps://")
    ):
        raise ValueError(
            f"rtsp_url must start with rtsp:// or rtsps://, got {rtsp_url!r}"
        )

    if (width is None) != (height is None):
        raise ValueError("width and height must be set together (or both unset)")

    cmd = [
        "ffmpeg",
        "-hide_banner",
        "-loglevel", "warning",
        "-f", "image2pipe",
        "-c:v", "mjpeg",
        "-framerate", _fmt_number(fps),
        "-i", "-",
    ]
    if width is not None and height is not None:
        cmd += ["-vf", f"scale={int(width)}:{int(height)}"]
    cmd += ["-c:v", str(encoder)]
    if encoder == "libx264":
        cmd += ["-preset", str(preset), "-tune", "zerolatency"]
    cmd += [
        "-pix_fmt", "yuv420p",
        "-g", str(keyint),
        "-keyint_min", str(keyint),
        "-bf", "0",
        "-b:v", str(bitrate),
        "-maxrate", str(bitrate),
        "-bufsize", _double_bitrate(bitrate),
        "-threads", str(threads),
        "-f", "rtsp",
        "-rtsp_transport", "tcp",
        str(rtsp_url),
    ]
    return cmd


def _fmt_number(value: float) -> str:
    return str(int(value)) if float(value).is_integer() else str(value)


def jpeg_size(data: bytes) -> tuple[int, int] | None:
    """Return (width, height) from a JPEG header, or None.

    Walks the JPEG marker segments until SOF0/SOF1/SOF2 is found.  Standalone
    markers (RSTn, TEM, fill bytes 0xFF) are skipped, and any truncation or
    non-JPEG input returns None instead of raising.
    """
    if not data or len(data) < 4:
        return None
    if data[0] != 0xFF or data[1] != 0xD8:
        return None

    i = 2
    n = len(data)
    while i < n:
        if data[i] != 0xFF:
            # Entropy-coded scan data before a frame header: nothing to parse.
            return None
        # Skip fill bytes (padding): one or more 0xFF before the marker byte.
        while i < n and data[i] == 0xFF:
            i += 1
        if i >= n:
            return None
        marker = data[i]
        i += 1

        if marker == 0xD8 or marker == 0x01 or 0xD0 <= marker <= 0xD7:
            continue  # SOI, TEM and RSTn are standalone
        if marker in (0xD9, 0xDA):
            # EOI (or SOS before a frame header): no dimensions available.
            return None

        if i + 2 > n:
            return None
        seg_len = int.from_bytes(data[i:i + 2], "big")
        if seg_len < 2 or i + seg_len > n:
            return None

        if marker in _SOF_MARKERS:
            # segment: len(2) precision(1) height(2) width(2) components(1)
            if seg_len < 7:
                return None
            height = int.from_bytes(data[i + 3:i + 5], "big")
            width = int.from_bytes(data[i + 5:i + 7], "big")
            if width == 0 or height == 0:
                return None
            return width, height
        i += seg_len
    return None


class Backoff:
    """Exponential restart delay: 1, 2, 4, 8, 10, 10, ... seconds."""

    def __init__(self, start: float = 1.0, maximum: float = 10.0):
        if start <= 0:
            raise ValueError("start must be > 0")
        if maximum < start:
            raise ValueError("maximum must be >= start")
        self.start = float(start)
        self.maximum = float(maximum)
        self._next = float(start)

    def next(self) -> float:
        """Return the delay to sleep before the next restart."""
        value = self._next
        self._next = min(self._next * 2.0, self.maximum)
        return value

    def reset(self) -> None:
        """Start again from `start`, e.g. after a healthy run."""
        self._next = self.start

    @staticmethod
    def healthy_for(seconds: float) -> bool:
        """True when a process has run `seconds`; the caller should then reset."""
        return seconds >= HEALTHY_RESET_SECONDS


class FrameSlot:
    """Thread-safe holder for the latest JPEG frame.

    `put` stores the bytes together with the dimensions parsed from the JPEG
    header, a monotonic receive timestamp and an increasing sequence number.
    `get` never consumes the frame: the writer may read it repeatedly to keep
    a constant output rate.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._data: bytes | None = None
        self._size: tuple[int, int] | None = None
        self._ts = 0.0
        self._seq = 0

    def put(self, data: bytes, now: float) -> int:
        """Store the newest frame; returns its sequence number."""
        size = jpeg_size(data)
        with self._lock:
            self._data = data
            self._size = size
            self._ts = float(now)
            self._seq += 1
            return self._seq

    def get(self) -> tuple[bytes | None, tuple[int, int] | None, float, int]:
        """Return (data, size, timestamp, seq); (None, None, 0.0, 0) before the first put."""
        with self._lock:
            return self._data, self._size, self._ts, self._seq


class RateStats:
    """Frame and restart counters with rate snapshots over an interval."""

    def __init__(self, now: float = 0.0) -> None:
        self._lock = threading.Lock()
        self._received = 0
        self._written = 0
        self._restarts = 0
        self._last = float(now)

    def inc_received(self, n: int = 1) -> None:
        with self._lock:
            self._received += n

    def inc_written(self, n: int = 1) -> None:
        with self._lock:
            self._written += n

    def inc_restart(self) -> None:
        with self._lock:
            self._restarts += 1

    def snapshot_and_reset(self, now: float) -> dict:
        """Return counters and per-second rates since the previous snapshot.

        Keys: received_fps, written_fps, received, written, restarts,
        interval_s.  The interval is measured from the previous snapshot (or
        from the constructor's `now` for the first call); a zero-length
        interval yields 0.0 rates.
        """
        now = float(now)
        with self._lock:
            received, written, restarts = self._received, self._written, self._restarts
            self._received = self._written = self._restarts = 0
            elapsed = max(0.0, now - self._last)
            self._last = now
        return {
            "received_fps": received / elapsed if elapsed > 0 else 0.0,
            "written_fps": written / elapsed if elapsed > 0 else 0.0,
            "received": received,
            "written": written,
            "restarts": restarts,
            "interval_s": elapsed,
        }
