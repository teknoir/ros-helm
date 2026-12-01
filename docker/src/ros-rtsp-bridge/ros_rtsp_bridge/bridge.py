#!/usr/bin/env python3
"""ROS 2 node that republishes a JPEG CompressedImage topic as an RTSP stream.

The node subscribes to a ``sensor_msgs/CompressedImage`` topic, keeps only the
latest frame and feeds it to a supervised ``ffmpeg`` process that encodes H.264
and publishes over RTSP (TCP) to a mediamtx server, where an NVR can record it
and run object detection on it.

Run with::

    python3 -m ros_rtsp_bridge.bridge --ros-args -p topic:=/camera/image/compressed
"""

from __future__ import annotations

import collections
import signal
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

from ros_rtsp_bridge.core import Backoff, FrameSlot, RateStats, build_ffmpeg_cmd

STDERR_TAIL_LINES = 20
STATS_INTERVAL_SEC = 30.0
TERMINATE_GRACE_SEC = 3.0
SLEEP_STEP_SEC = 0.1


class RosRtspBridge(Node):
    """Bridge node: CompressedImage (JPEG) -> ffmpeg -> RTSP."""

    def __init__(self) -> None:
        super().__init__("ros_rtsp_bridge")

        self.declare_parameter("topic", "/humanoid/camera/image/compressed")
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

        if self._fps <= 0:
            raise ValueError(f"fps must be > 0, got {self._fps!r}")
        if self._stale_timeout < 0:
            raise ValueError(f"stale_timeout must be >= 0, got {self._stale_timeout!r}")
        if self._width < 0 or self._height < 0:
            raise ValueError("width and height must be >= 0 (0 = keep source size)")
        if (self._width == 0) != (self._height == 0):
            raise ValueError("width and height must both be 0 (keep source size) or both set")

        if self._keyint <= 0:
            # Two keyframes per second by default keeps a new RTSP client fast.
            self._keyint = max(1, int(round(2.0 * self._fps)))

        # Fail at startup, with a clear ROS log line, on a bad URL or encoder.
        self._ffmpeg_cmd = self._make_cmd(None)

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

        self._writer = threading.Thread(
            target=self._writer_loop, name="rtsp-writer", daemon=True
        )

        self._sub = self.create_subscription(
            CompressedImage, self._topic, self._on_image, qos_profile_sensor_data
        )

        self.get_logger().info(
            f"Bridging {self._topic} -> {self._rtsp_url} at {self._fps:g} fps "
            f"({self._encoder}, {self._bitrate})"
        )
        self.get_logger().debug("ffmpeg command: " + " ".join(self._ffmpeg_cmd))
        self._writer.start()

    # ------------------------------------------------------------------ input

    def _on_image(self, msg: CompressedImage) -> None:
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

    # ------------------------------------------------------------- writer loop

    def _writer_loop(self) -> None:
        period = 1.0 / self._fps
        last_seq = 0
        last_data: bytes | None = None
        stale = False
        next_tick = time.monotonic()
        next_stats = time.monotonic() + STATS_INTERVAL_SEC

        while not self._stop_event.is_set():
            now = time.monotonic()
            data, size, ts, seq = self._slot.get()

            if data is not None:
                if seq != last_seq:
                    if stale:
                        self.get_logger().info("Image topic is publishing again")
                    last_seq = seq
                    last_data = data
                    stale = False

                try:
                    if self._proc is None:
                        self._start_ffmpeg(size)
                    elif (
                        size is not None
                        and self._last_size is not None
                        and size != self._last_size
                        and self._width == 0
                    ):
                        # x264 cannot change resolution mid-stream: restart.
                        self.get_logger().warning(
                            f"Frame size changed {self._last_size} -> {size}; "
                            "restarting ffmpeg"
                        )
                        self._stop_ffmpeg()
                        self._start_ffmpeg(size)
                except OSError as exc:
                    self._handle_failure(f"cannot start ffmpeg: {exc}")

                if self._proc is not None and last_data is not None:
                    if self._write_frame(last_data):
                        self._stats.inc_written()

                if not stale and now - ts >= self._stale_timeout:
                    stale = True
                    self.get_logger().warning(
                        f"No new image on {self._topic} for "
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

    # ---------------------------------------------------------------- ffmpeg

    def _make_cmd(self, size: tuple[int, int] | None) -> list[str]:
        width = height = None
        if self._width > 0 and self._height > 0:
            width, height = self._width, self._height
        elif size is not None:
            # Keep the source resolution: no scale filter at all.
            width = height = None
        return build_ffmpeg_cmd(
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

    def _start_ffmpeg(self, size: tuple[int, int] | None) -> None:
        cmd = self._make_cmd(size)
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
        self._stop_event.set()
        if self._writer.is_alive() and threading.current_thread() is not self._writer:
            self._writer.join(timeout=TERMINATE_GRACE_SEC * 2)
        self._stop_ffmpeg()


def main(args=None) -> int:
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
