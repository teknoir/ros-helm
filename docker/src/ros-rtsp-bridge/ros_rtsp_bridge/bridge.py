#!/usr/bin/env python3
"""ROS 2 node that republishes camera images as an RTSP stream.

The node subscribes to one or more ``sensor_msgs/CompressedImage`` (JPEG) or
``sensor_msgs/Image`` (raw) topics, keeps only the latest frame and feeds it to
a supervised ``ffmpeg`` process that encodes H.264 and publishes over RTSP
(TCP) to a mediamtx server, where an NVR can record it and run object
detection on it.  Several raw topics can be stacked vertically into one
frame (a stereo pair), paired by their header stamps.

Run with::

    python3 -m ros_rtsp_bridge.bridge --ros-args -p topic:=/camera/image/compressed

    python3 -m ros_rtsp_bridge.bridge --ros-args \\
        -p "topics:=['/kitti/camera_color_left/image_raw','/kitti/camera_color_right/image_raw']" \\
        -p layout:=vstack -p rtsp_url:=rtsp://mediamtx:8554/kitti-stereo
"""

from __future__ import annotations

import collections
import functools
import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import CompressedImage, Image

from ros_rtsp_bridge.core import (
    Backoff,
    FrameSlot,
    RateStats,
    StereoSyncBuffer,
    build_ffmpeg_cmd,
    needs_graph_discovery,
    raw_encoding_info,
    repack_raw_image,
)

STDERR_TAIL_LINES = 20
STATS_INTERVAL_SEC = 30.0
TERMINATE_GRACE_SEC = 3.0
SLEEP_STEP_SEC = 0.1
DISCOVERY_PERIOD_SEC = 0.5

IMAGE_MSGTYPE = "sensor_msgs/msg/Image"
COMPRESSED_MSGTYPE = "sensor_msgs/msg/CompressedImage"

INPUT_MODES = ("auto", "raw", "compressed")
LAYOUTS = ("single", "vstack")
RELIABILITIES = ("best_effort", "reliable")


class RosRtspBridge(Node):
    """Bridge node: camera image topics -> ffmpeg -> RTSP."""

    def __init__(self) -> None:
        super().__init__("ros_rtsp_bridge")

        self.declare_parameter("topic", "/humanoid/camera/image/compressed")
        self.declare_parameter("topics", [""])
        self.declare_parameter("rtsp_url", "rtsp://mediamtx:8554/humanoid-cam")
        self.declare_parameter("fps", 10.0)
        self.declare_parameter("bitrate", "2M")
        self.declare_parameter("encoder", "libx264")
        self.declare_parameter("preset", "veryfast")
        self.declare_parameter("threads", 2)
        self.declare_parameter("keyint", 0)
        self.declare_parameter("width", 0)
        self.declare_parameter("height", 0)
        self.declare_parameter("stale_timeout", 5.0)
        self.declare_parameter("input", "auto")
        self.declare_parameter("layout", "single")
        self.declare_parameter("sync_tolerance", 0.05)
        self.declare_parameter("reliability", "best_effort")

        self._topic = str(self.get_parameter("topic").value)
        self._rtsp_url = str(self.get_parameter("rtsp_url").value)
        self._fps = float(self.get_parameter("fps").value)
        self._bitrate = str(self.get_parameter("bitrate").value)
        self._encoder = str(self.get_parameter("encoder").value)
        self._preset = str(self.get_parameter("preset").value)
        self._threads = int(self.get_parameter("threads").value)
        self._keyint = int(self.get_parameter("keyint").value)
        self._width = int(self.get_parameter("width").value)
        self._height = int(self.get_parameter("height").value)
        self._stale_timeout = float(self.get_parameter("stale_timeout").value)
        self._input = str(self.get_parameter("input").value).strip().lower()
        self._layout = str(self.get_parameter("layout").value).strip().lower()
        self._sync_tolerance = float(self.get_parameter("sync_tolerance").value)
        self._reliability = str(self.get_parameter("reliability").value).strip().lower()

        self._topics = self._resolve_topics()
        self._validate()

        if self._keyint <= 0:
            # Two keyframes per second by default keeps a new RTSP client fast.
            self._keyint = max(1, int(round(2.0 * self._fps)))

        if self._reliability == "reliable":
            self._qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST,
                depth=5,
            )
        else:
            self._qos = qos_profile_sensor_data

        # Fail at startup, with a clear ROS log line, on a bad URL or encoder.
        self._validation_cmd = self._make_cmd(None, None, "compressed")

        self._slot = FrameSlot()
        self._stats = RateStats(now=time.monotonic())
        self._stop_event = threading.Event()

        self._proc: subprocess.Popen | None = None
        self._proc_started = 0.0
        self._stderr_tail: collections.deque[str] = collections.deque(
            maxlen=STDERR_TAIL_LINES
        )
        self._backoff = Backoff()
        self._backoff_reset = False
        self._last_size: tuple[int, int] | None = None
        self._last_pix_fmt: str | None = None

        self._mode: str | None = None  # resolved input: "raw" or "compressed"
        self._sync: StereoSyncBuffer | None = None
        self._subscriptions: list = []
        self._discovery_timer = None

        self._writer = threading.Thread(
            target=self._writer_loop, name="rtsp-writer", daemon=True
        )

        if self._input == "auto":
            if self._layout == "vstack":
                # vstack only accepts raw sensor_msgs/Image; no graph lookup needed.
                self._setup_subscriptions("raw")
            else:
                self._discovery_timer = self.create_timer(
                    DISCOVERY_PERIOD_SEC, self._discover
                )
        else:
            self._setup_subscriptions(self._input)

        self.get_logger().info(
            f"Bridging {self._topics} -> {self._rtsp_url} at {self._fps:g} fps "
            f"({self._encoder}, {self._bitrate}), input {self._input}, "
            f"layout {self._layout}, {self._reliability}"
        )
        self.get_logger().debug(
            "ffmpeg command: " + " ".join(self._validation_cmd)
        )
        self._writer.start()

    # ------------------------------------------------------------- parameters

    def _resolve_topics(self) -> list[str]:
        value = self.get_parameter("topics").value
        if isinstance(value, str):
            value = [value]
        topics = [str(item).strip() for item in (value or []) if str(item).strip()]
        if topics:
            return topics
        return [self._topic] if self._topic else []

    def _validate(self) -> None:
        if not self._topics:
            raise ValueError("no topic configured (set 'topic' or 'topics')")
        if self._input not in INPUT_MODES:
            raise ValueError(
                f"input must be one of {INPUT_MODES}, got {self._input!r}"
            )
        if self._layout not in LAYOUTS:
            raise ValueError(
                f"layout must be one of {LAYOUTS}, got {self._layout!r}"
            )
        if self._reliability not in RELIABILITIES:
            raise ValueError(
                f"reliability must be one of {RELIABILITIES}, got {self._reliability!r}"
            )
        if self._sync_tolerance < 0:
            raise ValueError(
                f"sync_tolerance must be >= 0, got {self._sync_tolerance!r}"
            )
        if self._layout == "single" and len(self._topics) != 1:
            raise ValueError(
                f"layout single takes exactly one topic, got {self._topics}"
            )
        if self._layout == "vstack":
            if len(self._topics) < 2:
                raise ValueError(
                    f"layout vstack needs at least 2 topics, got {self._topics}"
                )
            if self._input == "compressed":
                raise ValueError("layout vstack needs raw sensor_msgs/Image topics")
        if self._fps <= 0:
            raise ValueError(f"fps must be > 0, got {self._fps!r}")
        if self._stale_timeout < 0:
            raise ValueError(f"stale_timeout must be >= 0, got {self._stale_timeout!r}")
        if self._width < 0 or self._height < 0:
            raise ValueError("width and height must be >= 0 (0 = keep source size)")
        if (self._width == 0) != (self._height == 0):
            raise ValueError("width and height must both be 0 (keep source size) or both set")

    # ------------------------------------------------------------------ input

    def _discover(self) -> None:
        """Resolve the message type of every topic once it is in the graph."""
        graph: dict[str, set[str]] = {}
        for name, types in self.get_topic_names_and_types():
            graph.setdefault(name, set()).update(types)

        mode: str | None = None
        for topic in self._topics:
            types = graph.get(topic)
            if not types:
                if (
                    os.environ.get("ROS_DISCOVERY_SERVER")
                    and os.environ.get("ROS_SUPER_CLIENT", "").strip().upper()
                    != "TRUE"
                ):
                    self.get_logger().warning(
                        f"Topic {topic} not in ROS graph; with ROS_DISCOVERY_SERVER "
                        "auto-detection needs ROS_SUPER_CLIENT=TRUE or -p input:=raw|compressed",
                        throttle_duration_sec=30.0,
                    )
                return  # not advertised yet: try again next tick
            if IMAGE_MSGTYPE in types:
                found = "raw"
            elif COMPRESSED_MSGTYPE in types:
                found = "compressed"
            else:
                self.get_logger().warning(
                    f"Topic {topic} has unsupported type {sorted(types)}; "
                    "waiting for sensor_msgs/Image or CompressedImage",
                    throttle_duration_sec=10.0,
                )
                return
            if mode is None:
                mode = found
            elif found != mode:
                self.get_logger().error(
                    "Topics mix raw and compressed images: "
                    f"{self._topics}; cannot bridge them"
                )
                self.request_stop()
                return

        try:
            self._setup_subscriptions(mode)
        except ValueError as exc:
            self.get_logger().error(f"Cannot bridge {self._topics}: {exc}")
            self.request_stop()
            return
        self._cancel_discovery()

    def _cancel_discovery(self) -> None:
        timer, self._discovery_timer = self._discovery_timer, None
        if timer is not None:
            timer.cancel()

    def _setup_subscriptions(self, mode: str | None) -> None:
        if self._subscriptions:
            return
        if mode not in ("raw", "compressed"):
            raise ValueError(f"unresolved input mode {mode!r}")
        if self._layout == "vstack":
            if mode != "raw":
                raise ValueError("layout vstack needs raw sensor_msgs/Image topics")
            self._sync = StereoSyncBuffer(len(self._topics), self._sync_tolerance)
        else:
            if len(self._topics) != 1:
                raise ValueError("layout single takes exactly one topic")
        self._mode = mode

        if mode == "compressed":
            for topic in self._topics:
                self._subscriptions.append(
                    self.create_subscription(
                        CompressedImage, topic, self._on_compressed, self._qos
                    )
                )
        else:
            for index, topic in enumerate(self._topics):
                self._subscriptions.append(
                    self.create_subscription(
                        Image,
                        topic,
                        functools.partial(self._on_raw, index),
                        self._qos,
                    )
                )

    def _on_compressed(self, msg: CompressedImage) -> None:
        fmt = (msg.format or "").lower()
        if "jpeg" not in fmt and "jpg" not in fmt:
            self.get_logger().error(
                f"Dropping image with unsupported format {msg.format!r} "
                "(need JPEG)",
                throttle_duration_sec=10.0,
            )
            return
        self._slot.put(bytes(msg.data), time.monotonic())
        self._stats.inc_received()

    def _on_raw(self, index: int, msg: Image) -> None:
        info = raw_encoding_info(msg.encoding)
        if info is None:
            self.get_logger().error(
                f"Dropping image with unsupported encoding {msg.encoding!r} "
                f"on {self._topics[index]}",
                throttle_duration_sec=10.0,
            )
            return
        pix_fmt, bpp = info
        try:
            raw = repack_raw_image(msg.data, msg.width, msg.height, msg.step, bpp)
        except ValueError as exc:
            self.get_logger().error(
                f"Dropping image on {self._topics[index]}: {exc}",
                throttle_duration_sec=10.0,
            )
            return

        now = time.monotonic()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self._sync is not None:
            stacked = self._sync.update(
                index, stamp, int(msg.width), int(msg.height), pix_fmt, raw
            )
            if stacked is None:
                return  # waiting for the partner frame
            width, height, pix_fmt, raw = stacked
            self._slot.put(raw, now, size=(width, height), pix_fmt=pix_fmt)
        else:
            self._slot.put(
                raw, now, size=(int(msg.width), int(msg.height)), pix_fmt=pix_fmt
            )
        self._stats.inc_received()

    # ------------------------------------------------------------- writer loop

    def _writer_loop(self) -> None:
        period = 1.0 / self._fps
        last_seq = 0
        last_data: bytes | None = None
        last_size: tuple[int, int] | None = None
        last_fmt: str | None = None
        stale = False
        next_tick = time.monotonic()
        next_stats = time.monotonic() + STATS_INTERVAL_SEC

        while not self._stop_event.is_set():
            now = time.monotonic()
            data, size, pix_fmt, ts, seq = self._slot.get_with_format()

            if data is not None:
                if seq != last_seq:
                    if stale:
                        self.get_logger().info("Image topic is publishing again")
                    last_seq = seq
                    last_data = data
                    last_size = size
                    last_fmt = pix_fmt
                    stale = False

                try:
                    if self._proc is None:
                        if self._input_ready(last_size, last_fmt):
                            self._start_ffmpeg(last_size, last_fmt)
                    elif self._input_changed(last_size, last_fmt):
                        # x264 and rawvideo cannot change input mid-stream.
                        self.get_logger().warning(
                            f"Frame format changed to {last_size} {last_fmt}; "
                            "restarting ffmpeg"
                        )
                        self._stop_ffmpeg()
                        self._start_ffmpeg(last_size, last_fmt)
                except OSError as exc:
                    self._handle_failure(f"cannot start ffmpeg: {exc}")

                if self._proc is not None and last_data is not None:
                    if self._write_frame(last_data):
                        self._stats.inc_written()

                if not stale and now - ts >= self._stale_timeout:
                    stale = True
                    self.get_logger().warning(
                        f"No new image on {self._topics} for "
                        f"{now - ts:.1f}s; still repeating the last frame"
                    )

            # Detect a dead ffmpeg even when no write happened this tick.
            if self._proc is not None:
                code = self._proc.poll()
                if code is not None:
                    self._handle_failure(f"ffmpeg exited with code {code}")

            # A process that lives long enough is healthy: reset the backoff.
            if (
                self._proc is not None
                and not self._backoff_reset
                and Backoff.healthy_for(now - self._proc_started)
            ):
                self._backoff.reset()
                self._backoff_reset = True

            if now >= next_stats:
                self._log_stats(now)
                next_stats = now + STATS_INTERVAL_SEC

            # Constant-rate pacing on a monotonic clock.
            next_tick += period
            delay = next_tick - time.monotonic()
            if delay > 0:
                self._stop_event.wait(delay)
            else:
                next_tick = time.monotonic()  # fell behind: do not rush to catch up

    def _input_ready(
        self, size: tuple[int, int] | None, pix_fmt: str | None
    ) -> bool:
        """ffmpeg can only start once a raw frame's geometry is known."""
        if self._mode == "raw":
            return size is not None and pix_fmt is not None
        return True

    def _input_changed(
        self, size: tuple[int, int] | None, pix_fmt: str | None
    ) -> bool:
        if size is None or self._last_size is None:
            return False
        if self._mode == "raw":
            return size != self._last_size or pix_fmt != self._last_pix_fmt
        return size != self._last_size and self._width == 0

    # ---------------------------------------------------------------- ffmpeg

    def _make_cmd(
        self,
        size: tuple[int, int] | None,
        pix_fmt: str | None,
        mode: str,
    ) -> list[str]:
        width = height = None
        if self._width > 0 and self._height > 0:
            width, height = self._width, self._height
        common = dict(
            rtsp_url=self._rtsp_url,
            fps=self._fps,
            bitrate=self._bitrate,
            encoder=self._encoder,
            threads=self._threads,
            keyint=self._keyint,
            width=width,
            height=height,
            preset=self._preset,
        )
        if mode == "raw":
            if size is None or not pix_fmt:
                raise ValueError("raw input needs a frame size and pixel format")
            return build_ffmpeg_cmd(
                **common,
                input_format="rawvideo",
                raw_pix_fmt=pix_fmt,
                raw_width=size[0],
                raw_height=size[1],
            )
        return build_ffmpeg_cmd(**common)

    def _start_ffmpeg(
        self, size: tuple[int, int] | None, pix_fmt: str | None
    ) -> None:
        cmd = self._make_cmd(size, pix_fmt, self._mode or "compressed")
        self._stderr_tail.clear()
        proc = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
        )
        self._proc = proc
        self._proc_started = time.monotonic()
        self._backoff_reset = False
        self._last_size = size
        self._last_pix_fmt = pix_fmt
        self.get_logger().debug("ffmpeg command: " + " ".join(cmd))
        self.get_logger().info(f"Started ffmpeg (pid {proc.pid}) for {self._rtsp_url}")
        threading.Thread(
            target=self._drain_stderr, args=(proc,), name="ffmpeg-stderr", daemon=True
        ).start()

    def _drain_stderr(self, proc: subprocess.Popen) -> None:
        stream = proc.stderr
        if stream is None:
            return
        try:
            for raw in iter(stream.readline, b""):
                line = raw.decode("utf-8", "replace").rstrip()
                if not line:
                    continue
                self._stderr_tail.append(line)
                self.get_logger().warning(f"ffmpeg: {line}")
        except (OSError, ValueError):
            pass
        finally:
            try:
                stream.close()
            except OSError:
                pass

    def _write_frame(self, data: bytes) -> bool:
        proc = self._proc
        if proc is None or proc.stdin is None:
            return False
        try:
            proc.stdin.write(data)
            proc.stdin.flush()
            return True
        except (BrokenPipeError, OSError) as exc:
            self._handle_failure(f"writing to ffmpeg failed: {exc}")
            return False

    def _stop_ffmpeg(self) -> None:
        proc = self._proc
        self._proc = None
        self._last_size = None
        self._last_pix_fmt = None
        if proc is None:
            return
        if proc.stdin is not None:
            try:
                proc.stdin.close()
            except (BrokenPipeError, OSError):
                pass
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=TERMINATE_GRACE_SEC)
            except subprocess.TimeoutExpired:
                proc.kill()
                try:
                    proc.wait(timeout=TERMINATE_GRACE_SEC)
                except subprocess.TimeoutExpired:
                    self.get_logger().error(f"ffmpeg pid {proc.pid} did not exit after SIGKILL")

    def _handle_failure(self, reason: str) -> None:
        """Tear down the failed process, log why, back off, and retry later."""
        self._stats.inc_restart()
        tail = list(self._stderr_tail)[-5:]
        self._stop_ffmpeg()
        delay = self._backoff.next()
        self.get_logger().error(
            f"{reason}; last ffmpeg output: {tail if tail else 'none'}; "
            f"restarting in {delay:.1f}s"
        )
        self._sleep_interruptible(delay)

    def _sleep_interruptible(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while not self._stop_event.is_set():
            remaining = end - time.monotonic()
            if remaining <= 0:
                return
            self._stop_event.wait(min(SLEEP_STEP_SEC, remaining))

    def _log_stats(self, now: float) -> None:
        snap = self._stats.snapshot_and_reset(now)
        _, size, _, _ = self._slot.get()
        proc = self._proc
        pid = proc.pid if proc is not None else None
        self.get_logger().info(
            f"received {snap['received_fps']:.2f} fps, "
            f"written {snap['written_fps']:.2f} fps, "
            f"restarts {snap['restarts']}, "
            f"frame {size[0] if size else '?'}x{size[1] if size else '?'}, "
            f"ffmpeg pid {pid if pid is not None else 'none'}"
        )

    # --------------------------------------------------------------- shutdown

    def request_stop(self) -> None:
        """Ask the writer to stop (called from a signal handler)."""
        self._stop_event.set()

    @property
    def stop_requested(self) -> bool:
        return self._stop_event.is_set()

    def shutdown(self) -> None:
        """Stop the writer thread and the ffmpeg process."""
        self._cancel_discovery()
        self._stop_event.set()
        if self._writer.is_alive() and threading.current_thread() is not self._writer:
            self._writer.join(timeout=TERMINATE_GRACE_SEC * 2)
        self._stop_ffmpeg()


def main(args=None) -> int:
    argv = sys.argv[1:] if args is None else list(args)
    if (
        os.environ.get("ROS_DISCOVERY_SERVER")
        and os.environ.get("ROS_SUPER_CLIENT", "").strip().upper() != "TRUE"
        and needs_graph_discovery(argv)
    ):
        os.environ["ROS_SUPER_CLIENT"] = "TRUE"
    rclpy.init(args=args)
    node = None
    try:
        try:
            node = RosRtspBridge()
        except (ValueError, RuntimeError) as exc:
            rclpy.logging.get_logger("ros_rtsp_bridge").fatal(
                f"Cannot start: {exc}"
            )
            return 1

        def _on_signal(signum, _frame):
            node.request_stop()

        signal.signal(signal.SIGINT, _on_signal)
        signal.signal(signal.SIGTERM, _on_signal)

        try:
            while rclpy.ok() and not node.stop_requested:
                rclpy.spin_once(node, timeout_sec=0.2)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        return 0
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
