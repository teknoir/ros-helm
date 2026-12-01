"""Unit tests for ros_rtsp_bridge.core (no rclpy, no ROS, no numpy)."""

import threading

import pytest

from ros_rtsp_bridge.core import (
    HEALTHY_RESET_SECONDS,
    Backoff,
    FrameSlot,
    RateStats,
    build_ffmpeg_cmd,
    jpeg_size,
)


# --------------------------------------------------------------------- helpers


def make_jpeg(width: int, height: int, pad_ff: int = 0) -> bytes:
    """Build a minimal but structurally valid JPEG header for (width, height)."""
    out = bytearray(b"\xff\xd8")  # SOI
    # APP0 / JFIF segment: len=16, "JFIF\0", version 1.1, units, density, thumb
    app0 = bytes(
        b"\xff\xe0" + (16).to_bytes(2, "big") + b"JFIF\x00\x01\x01\x00\x00\x01\x00\x01\x00\x00"
    )
    out += app0
    # A few 0xFF padding bytes before the SOF marker (legal: fill bytes).
    out += b"\xff" * pad_ff
    # SOF0: len=11, precision 8, height, width, 1 component
    sof = (
        b"\xff\xc0"
        + (11).to_bytes(2, "big")
        + b"\x08"
        + int(height).to_bytes(2, "big")
        + int(width).to_bytes(2, "big")
        + b"\x01\x01\x11\x00"
    )
    out += sof
    out += b"\xff\xda" + (8).to_bytes(2, "big") + b"\x01\x01\x00\x00\x3f\x00"
    out += b"\x12\x34\x56"  # fake entropy data
    out += b"\xff\xd9"  # EOI
    return bytes(out)


# ----------------------------------------------------------- build_ffmpeg_cmd


def test_cmd_libx264():
    cmd = build_ffmpeg_cmd(
        "rtsp://mediamtx:8554/cam",
        fps=10.0,
        bitrate="2M",
        encoder="libx264",
        threads=2,
        keyint=20,
    )
    assert cmd[0] == "ffmpeg"
    assert cmd[cmd.index("-f") + 1] == "image2pipe"
    assert cmd[-1] == "rtsp://mediamtx:8554/cam"
    assert cmd[cmd.index("-rtsp_transport") + 1] == "tcp"
    assert cmd[cmd.index("-c:v") + 1] == "mjpeg"  # input codec
    assert "libx264" in cmd
    assert cmd[cmd.index("-preset") + 1] == "veryfast"
    assert cmd[cmd.index("-tune") + 1] == "zerolatency"
    assert cmd[cmd.index("-g") + 1] == "20"
    assert cmd[cmd.index("-keyint_min") + 1] == "20"
    assert cmd[cmd.index("-b:v") + 1] == "2M"
    assert cmd[cmd.index("-maxrate") + 1] == "2M"
    assert cmd[cmd.index("-bufsize") + 1] == "4M"
    assert cmd[cmd.index("-threads") + 1] == "2"
    assert cmd[cmd.index("-pix_fmt") + 1] == "yuv420p"
    assert cmd[cmd.index("-bf") + 1] == "0"
    assert "-vf" not in cmd


def test_cmd_nvenc_has_no_preset_or_tune():
    cmd = build_ffmpeg_cmd(
        "rtsps://host:322/cam",
        fps=15,
        bitrate="4000k",
        encoder="h264_nvenc",
        threads=1,
        keyint=30,
        preset="slow",
    )
    assert "-tune" not in cmd
    assert "-preset" not in cmd
    assert cmd[cmd.index("-bufsize") + 1] == "8000k"


def test_cmd_scale_when_both_dimensions_set():
    cmd = build_ffmpeg_cmd(
        "rtsp://h/p", fps=10, bitrate="1M", encoder="libx264",
        threads=1, keyint=10, width=1280, height=720,
    )
    assert cmd[cmd.index("-vf") + 1] == "scale=1280:720"


def test_cmd_fractional_fps():
    cmd = build_ffmpeg_cmd(
        "rtsp://h/p", fps=7.5, bitrate="1M", encoder="libx264",
        threads=1, keyint=15,
    )
    assert cmd[cmd.index("-framerate") + 1] == "7.5"


@pytest.mark.parametrize(
    "kwargs",
    [
        {"fps": 0},
        {"fps": -1},
        {"keyint": 0},
        {"threads": 0},
        {"rtsp_url": "http://host/path"},
        {"rtsp_url": "rtmp://host/path"},
        {"width": 640},  # height missing
    ],
)
def test_cmd_validation(kwargs):
    args = dict(
        rtsp_url="rtsp://h/p", fps=10, bitrate="2M", encoder="libx264",
        threads=1, keyint=10,
    )
    args.update(kwargs)
    with pytest.raises(ValueError):
        build_ffmpeg_cmd(**args)


# ------------------------------------------------------------------ jpeg_size


def test_jpeg_size_valid():
    assert jpeg_size(make_jpeg(320, 240)) == (320, 240)
    assert jpeg_size(make_jpeg(1920, 1080)) == (1920, 1080)


def test_jpeg_size_with_padding_ff():
    assert jpeg_size(make_jpeg(100, 50, pad_ff=3)) == (100, 50)


def test_jpeg_size_sof1_and_sof2():
    data = make_jpeg(640, 480)
    assert jpeg_size(data.replace(b"\xff\xc0", b"\xff\xc1", 1)) == (640, 480)
    assert jpeg_size(data.replace(b"\xff\xc0", b"\xff\xc2", 1)) == (640, 480)


def test_jpeg_size_non_jpeg():
    assert jpeg_size(b"") is None
    assert jpeg_size(b"not a jpeg at all") is None
    assert jpeg_size(b"\x89PNG\r\n\x1a\n") is None


def test_jpeg_size_truncated():
    data = make_jpeg(320, 240)
    assert jpeg_size(data[:2]) is None  # SOI only
    assert jpeg_size(data[:6]) is None  # inside the segment length
    assert jpeg_size(data[:12]) is None  # inside APP0 payload
    sof = data.index(b"\xff\xc0")
    assert jpeg_size(data[: sof + 6]) is None  # inside SOF, before height/width
    assert jpeg_size(b"\xff\xd8\xff") is None  # dangling marker


def test_jpeg_size_zero_dimensions():
    assert jpeg_size(make_jpeg(0, 0)) is None


# -------------------------------------------------------------------- Backoff


def test_backoff_sequence_and_reset():
    b = Backoff()
    assert [b.next() for _ in range(6)] == [1.0, 2.0, 4.0, 8.0, 10.0, 10.0]
    b.reset()
    assert b.next() == 1.0


def test_backoff_healthy_for():
    assert not Backoff.healthy_for(HEALTHY_RESET_SECONDS - 0.1)
    assert Backoff.healthy_for(HEALTHY_RESET_SECONDS)
    assert Backoff.healthy_for(HEALTHY_RESET_SECONDS + 5)


# ------------------------------------------------------------------ FrameSlot


def test_frame_slot_put_get_seq():
    slot = FrameSlot()
    assert slot.get() == (None, None, 0.0, 0)

    a = make_jpeg(320, 240)
    slot.put(a, 1.0)
    data, size, ts, seq = slot.get()
    assert data == a and size == (320, 240) and ts == 1.0 and seq == 1

    b = make_jpeg(640, 480)
    slot.put(b, 2.0)
    data, size, ts, seq = slot.get()
    assert data == b and size == (640, 480) and ts == 2.0 and seq == 2

    # get() does not consume: a second read returns the same frame.
    assert slot.get()[3] == 2


def test_frame_slot_non_jpeg_still_stores_without_size():
    slot = FrameSlot()
    slot.put(b"\x00\x01\x02", 5.0)
    data, size, ts, seq = slot.get()
    assert data == b"\x00\x01\x02" and size is None and ts == 5.0 and seq == 1


def test_frame_slot_thread_safe():
    slot = FrameSlot()
    jpeg = make_jpeg(64, 64)

    def worker():
        for i in range(200):
            slot.put(jpeg, float(i))

    threads = [threading.Thread(target=worker) for _ in range(4)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    _, _, _, seq = slot.get()
    assert seq == 800


# ------------------------------------------------------------------ RateStats


def test_rate_stats_rates_and_reset():
    stats = RateStats(now=0.0)
    for _ in range(10):
        stats.inc_received()
    for _ in range(8):
        stats.inc_written()
    stats.inc_restart()

    snap = stats.snapshot_and_reset(2.0)
    assert snap["received"] == 10
    assert snap["written"] == 8
    assert snap["restarts"] == 1
    assert snap["interval_s"] == pytest.approx(2.0)
    assert snap["received_fps"] == pytest.approx(5.0)
    assert snap["written_fps"] == pytest.approx(4.0)

    # Counters reset, interval is measured from the previous snapshot.
    snap2 = stats.snapshot_and_reset(4.0)
    assert snap2["received"] == 0 and snap2["restarts"] == 0
    assert snap2["interval_s"] == pytest.approx(2.0)
    assert snap2["received_fps"] == 0.0


def test_rate_stats_zero_interval():
    stats = RateStats(now=1.0)
    stats.inc_received()
    snap = stats.snapshot_and_reset(1.0)
    assert snap["interval_s"] == 0.0
    assert snap["received_fps"] == 0.0
