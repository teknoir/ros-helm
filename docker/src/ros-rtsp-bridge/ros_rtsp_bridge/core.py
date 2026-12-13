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

# A sensor_msgs/Image encoding -> (ffmpeg rawvideo pix_fmt, bytes per pixel).
RAW_ENCODINGS: dict[str, tuple[str, int]] = {
    "bgr8": ("bgr24", 3),
    "rgb8": ("rgb24", 3),
    "mono8": ("gray", 1),
    "bgra8": ("bgra", 4),
    "rgba8": ("rgba", 4),
}

# ffmpeg rawvideo pix_fmt -> bytes per pixel, to validate stacked frame sizes.
_RAW_PIX_FMT_BYTES = {pix_fmt: bpp for pix_fmt, bpp in RAW_ENCODINGS.values()}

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
    input_format: str = "mjpeg",
    raw_pix_fmt: str | None = None,
    raw_width: int | None = None,
    raw_height: int | None = None,
) -> list[str]:
    """Build the ffmpeg command that turns frames on stdin into RTSP.

    With ``input_format="mjpeg"`` (the default) frames are a plain
    concatenation of JPEG images (``-f image2pipe -c:v mjpeg``).  With
    ``input_format="rawvideo"`` they are raw pixel buffers described by
    ``raw_pix_fmt`` and ``raw_width`` x ``raw_height`` (``-f rawvideo``).

    Output is H.264 published to ``rtsp_url`` over TCP.  Unless ``width`` and
    ``height`` are given (then ``scale=`` is used), the crop filter makes the
    frame even-sized: ``crop=trunc(iw/2)*2:trunc(ih/2)*2``, so x264 never
    fails on an odd height such as 375 (it drops at most one row or column).

    `preset` and `-tune zerolatency` are only passed to x264; hardware
    encoders such as `h264_nvenc` do not accept them.

    Raises ValueError for out-of-range values, for non-RTSP URLs and for an
    unknown or incomplete input format.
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

    if input_format == "rawvideo":
        if not isinstance(raw_pix_fmt, str) or not raw_pix_fmt:
            raise ValueError("raw_pix_fmt is required for rawvideo input")
        if raw_width is None or raw_height is None:
            raise ValueError("raw_width and raw_height are required for rawvideo input")
        raw_width, raw_height = int(raw_width), int(raw_height)
        if raw_width <= 0 or raw_height <= 0:
            raise ValueError(
                f"raw_width and raw_height must be > 0, got {raw_width}x{raw_height}"
            )
    elif input_format != "mjpeg":
        raise ValueError(
            f"input_format must be 'mjpeg' or 'rawvideo', got {input_format!r}"
        )

    cmd = ["ffmpeg", "-hide_banner", "-loglevel", "warning"]
    if input_format == "rawvideo":
        cmd += [
            "-f", "rawvideo",
            "-pix_fmt", str(raw_pix_fmt),
            "-video_size", f"{raw_width}x{raw_height}",
            "-framerate", _fmt_number(fps),
            "-i", "-",
        ]
    else:
        cmd += [
            "-f", "image2pipe",
            "-c:v", "mjpeg",
            "-framerate", _fmt_number(fps),
            "-i", "-",
        ]
    if width is not None and height is not None:
        cmd += ["-vf", f"scale={int(width)}:{int(height)}"]
    else:
        # x264 needs even dimensions; a no-op for even frames.
        cmd += ["-vf", "crop=trunc(iw/2)*2:trunc(ih/2)*2:0:0"]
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


def raw_encoding_info(encoding: str) -> tuple[str, int] | None:
    """Map a sensor_msgs/Image encoding to (ffmpeg pix_fmt, bytes per pixel).

    Case-insensitive; returns None for encodings ffmpeg cannot take directly.
    """
    if not isinstance(encoding, str):
        return None
    return RAW_ENCODINGS.get(encoding.strip().lower())


def needs_graph_discovery(argv) -> bool:
    """True when CLI arguments leave the bridge needing ROS graph discovery.

    With a Fast DDS Discovery Server and ``ROS_SUPER_CLIENT=FALSE`` (the
    platform chart default), ``get_topic_names_and_types()`` does not see
    remote topics until the node already subscribes.  An explicit
    ``input:=raw``, ``input:=compressed`` or ``layout:=vstack`` skips graph
    discovery altogether; otherwise ``main`` turns on ``ROS_SUPER_CLIENT=TRUE``
    before ``rclpy.init()``.
    """
    items = [str(item) for item in (argv or ())]
    for index, token in enumerate(items):
        if token in ("-p", "--param") and index + 1 < len(items):
            candidate = items[index + 1]
        elif ":=" in token:
            candidate = token
        else:
            continue
        name, _, value = candidate.partition(":=")
        key = name.strip().lower()
        val = value.strip().lower()
        if key == "input" and val in ("raw", "compressed"):
            return False
        if key == "layout" and val == "vstack":
            return False
    return True


def repack_raw_image(
    data, width: int, height: int, step: int, bpp: int
) -> bytes:
    """Drop row padding: return `height` rows of `width * bpp` bytes.

    Throws ValueError for invalid geometry or a truncated buffer.  The common
    unpadded case returns the data unchanged (one copy, no row loop).
    """
    width, height, step, bpp = int(width), int(height), int(step), int(bpp)
    if width <= 0 or height <= 0 or bpp <= 0:
        raise ValueError(
            f"invalid image geometry {width}x{height}, {bpp} bytes per pixel"
        )
    row_bytes = width * bpp
    if step < row_bytes:
        raise ValueError(
            f"step {step} is smaller than a row ({width} x {bpp} = {row_bytes})"
        )
    needed = step * height
    if len(data) < needed:
        raise ValueError(f"truncated image buffer: {len(data)} < {needed} bytes")
    view = memoryview(data)
    if step == row_bytes and len(view) == needed:
        return bytes(view)
    return b"".join(
        bytes(view[row * step : row * step + row_bytes]) for row in range(height)
    )


def vstack_raw_frames(
    frames: list[tuple[int, int, str, bytes]],
) -> tuple[int, int, str, bytes]:
    """Stack raw frames vertically: (width, height, pix_fmt, buffer).

    Every frame must share the width and pixel format.  Raises ValueError for
    fewer than two frames or a mismatch.
    """
    frames = list(frames)
    if len(frames) < 2:
        raise ValueError(f"vstack needs at least 2 frames, got {len(frames)}")
    width, _height, pix_fmt = frames[0][0], frames[0][1], frames[0][2]
    width = int(width)
    if width <= 0 or not pix_fmt:
        raise ValueError(f"invalid first frame: width {width}, pix_fmt {pix_fmt!r}")
    bpp = _RAW_PIX_FMT_BYTES.get(pix_fmt)
    buffers = []
    total_height = 0
    for frame_width, frame_height, frame_fmt, buffer in frames:
        if int(frame_width) != width or frame_fmt != pix_fmt:
            raise ValueError(
                "vstack frames must share width and pixel format: "
                f"{width}/{pix_fmt!r} vs {frame_width}/{frame_fmt!r}"
            )
        if int(frame_height) <= 0:
            raise ValueError(f"invalid frame height {frame_height}")
        data = bytes(buffer)
        if bpp is not None and len(data) != width * int(frame_height) * bpp:
            raise ValueError(
                f"frame buffer is {len(data)} bytes, expected "
                f"{width * int(frame_height) * bpp} ({width}x{frame_height} {pix_fmt})"
            )
        buffers.append(data)
        total_height += int(frame_height)
    return width, total_height, pix_fmt, b"".join(buffers)


class StereoSyncBuffer:
    """Pair frames from several raw topics by their header stamps.

    ``update`` stores the latest frame for one topic index and returns the
    vertically stacked buffer once every topic has a frame with the same width
    and pixel format, whose stamps span at most ``sync_tolerance`` seconds.
    A stamp tuple is emitted at most once, so repeating the last pair is the
    writer's job, not this buffer's.
    """

    def __init__(self, count: int, sync_tolerance: float = 0.05) -> None:
        count = int(count)
        if count < 2:
            raise ValueError(f"need at least 2 topics, got {count}")
        sync_tolerance = float(sync_tolerance)
        if sync_tolerance < 0:
            raise ValueError("sync_tolerance must be >= 0")
        self._count = count
        self.sync_tolerance = sync_tolerance
        self._frames: list[tuple[float, int, int, str, bytes] | None] = [
            None
        ] * count
        self._last_emitted: tuple[float, ...] | None = None

    def update(
        self,
        index: int,
        stamp_sec: float,
        width: int,
        height: int,
        pix_fmt: str,
        data,
    ) -> tuple[int, int, str, bytes] | None:
        """Store frame ``index``; return the stacked pair when it is complete."""
        index = int(index)
        if not 0 <= index < self._count:
            raise IndexError(f"topic index {index} out of range 0..{self._count - 1}")
        self._frames[index] = (
            float(stamp_sec),
            int(width),
            int(height),
            str(pix_fmt),
            data,
        )
        if any(frame is None for frame in self._frames):
            return None

        frames = [frame for frame in self._frames if frame is not None]
        widths = {frame[1] for frame in frames}
        formats = {frame[3] for frame in frames}
        if len(widths) != 1 or len(formats) != 1:
            return None

        stamps = tuple(frame[0] for frame in frames)
        if max(stamps) - min(stamps) > self.sync_tolerance:
            return None
        if stamps == self._last_emitted:
            return None

        self._last_emitted = stamps
        return vstack_raw_frames(
            [(frame[1], frame[2], frame[3], frame[4]) for frame in frames]
        )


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
    """Thread-safe holder for the latest frame.

    `put` stores the bytes together with the frame size and pixel format, a
    monotonic receive timestamp and an increasing sequence number.  For JPEG
    input (no size or pixel format given) the size is parsed from the header.
    `get` / `get_with_format` never consume the frame: the writer may read it
    repeatedly to keep a constant output rate.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._data: bytes | None = None
        self._size: tuple[int, int] | None = None
        self._pix_fmt: str | None = None
        self._ts = 0.0
        self._seq = 0

    def put(
        self,
        data: bytes,
        now: float,
        *,
        size: tuple[int, int] | None = None,
        pix_fmt: str | None = None,
    ) -> int:
        """Store the newest frame; returns its sequence number.

        With neither `size` nor `pix_fmt` the size is parsed from a JPEG
        header (None when the bytes are not a readable JPEG).
        """
        if size is None and pix_fmt is None:
            size = jpeg_size(data)
        with self._lock:
            self._data = data
            self._size = tuple(size) if size is not None else None
            self._pix_fmt = pix_fmt
            self._ts = float(now)
            self._seq += 1
            return self._seq

    def get(self) -> tuple[bytes | None, tuple[int, int] | None, float, int]:
        """Return (data, size, timestamp, seq); (None, None, 0.0, 0) before the first put."""
        with self._lock:
            return self._data, self._size, self._ts, self._seq

    def get_with_format(
        self,
    ) -> tuple[bytes | None, tuple[int, int] | None, str | None, float, int]:
        """Return (data, size, pix_fmt, timestamp, seq)."""
        with self._lock:
            return self._data, self._size, self._pix_fmt, self._ts, self._seq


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
