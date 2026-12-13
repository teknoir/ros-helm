"""Unit tests for ros_rtsp_bridge.core (no rclpy, no ROS, no numpy)."""

import threading

import pytest

from ros_rtsp_bridge.core import (
    HEALTHY_RESET_SECONDS,
    RAW_ENCODINGS,
    Backoff,
    FrameSlot,
    RateStats,
    StereoSyncBuffer,
    build_ffmpeg_cmd,
    jpeg_size,
    needs_graph_discovery,
    raw_encoding_info,
    repack_raw_image,
    vstack_raw_frames,
)

CROP_FILTER = "crop=trunc(iw/2)*2:trunc(ih/2)*2:0:0"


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
    # x264 needs even sizes: crop (never scale) when no size is set.
    assert cmd[cmd.index("-vf") + 1] == CROP_FILTER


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
    assert cmd[cmd.index("-vf") + 1] == CROP_FILTER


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


# ---------------------------------------------------- build_ffmpeg_cmd: raw


def _raw_cmd(**kwargs):
    args = dict(
        rtsp_url="rtsp://h/kitti-stereo",
        fps=10.0,
        bitrate="3M",
        encoder="libx264",
        threads=2,
        keyint=20,
        input_format="rawvideo",
        raw_pix_fmt="bgr24",
        raw_width=1242,
        raw_height=750,
    )
    args.update(kwargs)
    return build_ffmpeg_cmd(**args)


def _last(cmd, flag):
    return [index for index, item in enumerate(cmd) if item == flag][-1]


def test_cmd_rawvideo_input():
    cmd = _raw_cmd()
    assert cmd[:4] == ["ffmpeg", "-hide_banner", "-loglevel", "warning"]
    assert cmd[cmd.index("-f") + 1] == "rawvideo"
    assert cmd[cmd.index("-pix_fmt") + 1] == "bgr24"  # input pix_fmt
    assert cmd[_last(cmd, "-pix_fmt") + 1] == "yuv420p"  # output pix_fmt
    assert cmd[cmd.index("-video_size") + 1] == "1242x750"
    assert cmd[cmd.index("-framerate") + 1] == "10"
    assert cmd[cmd.index("-i") + 1] == "-"
    assert cmd[-1] == "rtsp://h/kitti-stereo"
    # Raw frames also get the even-size guard (1242x750 is already even).
    assert cmd[cmd.index("-vf") + 1] == CROP_FILTER


def test_cmd_rawvideo_with_scale_still_scales():
    cmd = _raw_cmd(width=640, height=360)
    assert cmd[cmd.index("-vf") + 1] == "scale=640:360"
    assert cmd[cmd.index("-video_size") + 1] == "1242x750"


@pytest.mark.parametrize(
    "kwargs",
    [
        {"input_format": "h264"},
        {"raw_pix_fmt": None},
        {"raw_pix_fmt": ""},
        {"raw_width": None},
        {"raw_height": None},
        {"raw_width": 0},
        {"raw_height": -1},
    ],
)
def test_cmd_rawvideo_validation(kwargs):
    with pytest.raises(ValueError):
        _raw_cmd(**kwargs)


def test_cmd_mjpeg_is_the_default():
    default = build_ffmpeg_cmd(
        "rtsp://h/p", fps=10, bitrate="1M", encoder="libx264", threads=1, keyint=10
    )
    explicit = build_ffmpeg_cmd(
        "rtsp://h/p", fps=10, bitrate="1M", encoder="libx264", threads=1,
        keyint=10, input_format="mjpeg",
    )
    assert default == explicit
    assert default[default.index("-f") + 1] == "image2pipe"


# ------------------------------------------------------------ raw encodings


@pytest.mark.parametrize(
    "encoding,pix_fmt,bpp",
    [
        ("bgr8", "bgr24", 3),
        ("rgb8", "rgb24", 3),
        ("mono8", "gray", 1),
        ("bgra8", "bgra", 4),
        ("rgba8", "rgba", 4),
    ],
)
def test_raw_encoding_info(encoding, pix_fmt, bpp):
    assert raw_encoding_info(encoding) == (pix_fmt, bpp)
    assert raw_encoding_info(encoding.upper()) == (pix_fmt, bpp)
    assert raw_encoding_info(f"  {encoding.title()}  ") == (pix_fmt, bpp)


def test_raw_encoding_info_unknown():
    assert raw_encoding_info("yuv422") is None
    assert raw_encoding_info("") is None
    assert raw_encoding_info("16UC1") is None
    assert raw_encoding_info(None) is None
    assert set(RAW_ENCODINGS) == {"bgr8", "rgb8", "mono8", "bgra8", "rgba8"}


# ----------------------------------------------------------- repack_raw_image


def test_repack_unpadded_is_unchanged():
    data = bytes(range(12))  # 2x2 bgr8: 2 rows x 6 bytes
    assert repack_raw_image(data, 2, 2, 6, 3) == data


def test_repack_drops_row_padding():
    # 2x2 bgr8 with a step of 8: two padding bytes per row.
    row0 = b"\x01\x02\x03\x04\x05\x06"
    row1 = b"\x07\x08\x09\x0a\x0b\x0c"
    data = row0 + b"\xAA\xAA" + row1 + b"\xBB\xBB"
    assert repack_raw_image(data, 2, 2, 8, 3) == row0 + row1


def test_repack_ignores_trailing_bytes():
    data = b"\x00" * 6 + b"\xff\xff\xff"  # one 2x1 row plus junk
    assert repack_raw_image(data, 2, 1, 6, 3) == b"\x00" * 6


def test_repack_accepts_memoryview_and_bytearray():
    row = bytes(range(6))
    expected = row + row
    data = bytearray(row + b"\x00\x00" + row + b"\x00\x00")
    assert repack_raw_image(memoryview(data), 2, 2, 8, 3) == expected


@pytest.mark.parametrize(
    "kwargs",
    [
        {"width": 0},
        {"height": 0},
        {"width": -1},
        {"bpp": 0},
        {"step": 5},  # smaller than width * bpp
    ],
)
def test_repack_invalid_geometry(kwargs):
    args = dict(data=b"\x00" * 32, width=2, height=2, step=6, bpp=3)
    args.update(kwargs)
    with pytest.raises(ValueError):
        repack_raw_image(**args)


def test_repack_truncated_buffer():
    with pytest.raises(ValueError):
        repack_raw_image(b"\x00" * 11, 2, 2, 6, 3)


# ---------------------------------------------------------- vstack_raw_frames


def test_vstack_two_frames():
    left = (4, 2, "bgr24", b"L" * 24)
    right = (4, 2, "bgr24", b"R" * 24)
    assert vstack_raw_frames([left, right]) == (
        4,
        4,
        "bgr24",
        b"L" * 24 + b"R" * 24,
    )


def test_vstack_three_frames_sums_heights():
    frames = [
        (4, 2, "gray", b"a" * 8),
        (4, 3, "gray", b"b" * 12),
        (4, 1, "gray", b"c" * 4),
    ]
    width, height, pix_fmt, data = vstack_raw_frames(frames)
    assert (width, height, pix_fmt) == (4, 6, "gray")
    assert data == b"a" * 8 + b"b" * 12 + b"c" * 4


def test_vstack_rejects_fewer_than_two():
    with pytest.raises(ValueError):
        vstack_raw_frames([])
    with pytest.raises(ValueError):
        vstack_raw_frames([(10, 2, "gray", b"x")])


def test_vstack_rejects_mismatch():
    with pytest.raises(ValueError):
        vstack_raw_frames([(10, 2, "gray", b"x" * 20), (12, 2, "gray", b"y" * 24)])
    with pytest.raises(ValueError):
        vstack_raw_frames([(10, 2, "gray", b"x" * 20), (10, 2, "bgr24", b"y" * 60)])


def test_vstack_rejects_a_truncated_buffer():
    with pytest.raises(ValueError):
        vstack_raw_frames([(4, 2, "bgr24", b"x" * 23), (4, 2, "bgr24", b"y" * 24)])


def test_vstack_skips_the_size_check_for_an_unknown_format():
    # Unknown pixel formats are passed through without a size check.
    assert vstack_raw_frames([(4, 2, "xyz", b"a"), (4, 2, "xyz", b"b")]) == (
        4,
        4,
        "xyz",
        b"ab",
    )


def test_vstack_rejects_bad_geometry():
    with pytest.raises(ValueError):
        vstack_raw_frames([(10, 0, "gray", b""), (10, 2, "gray", b"x" * 20)])
    with pytest.raises(ValueError):
        vstack_raw_frames([(0, 2, "gray", b""), (0, 2, "gray", b"")])


# ------------------------------------------------------------ StereoSyncBuffer


def _pair(buffer, left_stamp, right_stamp, width=4, height=2, fmt="bgr24"):
    left = buffer.update(0, left_stamp, width, height, fmt, b"L" * 24)
    if left is not None:
        return left
    return buffer.update(1, right_stamp, width, height, fmt, b"R" * 24)


def test_sync_waits_for_the_partner():
    buffer = StereoSyncBuffer(2)
    assert buffer.update(0, 100.0, 4, 2, "bgr24", b"L" * 24) is None
    result = buffer.update(1, 100.01, 4, 2, "bgr24", b"R" * 24)
    assert result == (4, 4, "bgr24", b"L" * 24 + b"R" * 24)


def test_sync_emits_each_stamp_tuple_once():
    buffer = StereoSyncBuffer(2)
    assert _pair(buffer, 100.0, 100.01) is not None
    # The same pair again (e.g. a re-delivery) is not emitted twice.
    assert buffer.update(0, 100.0, 4, 2, "bgr24", b"L" * 24) is None
    assert buffer.update(1, 100.01, 4, 2, "bgr24", b"R" * 24) is None
    # New stamps produce a new pair.
    assert _pair(buffer, 100.1, 100.11) is not None


def test_sync_rejects_stamps_outside_tolerance():
    buffer = StereoSyncBuffer(2, sync_tolerance=0.05)
    assert buffer.update(0, 100.0, 4, 2, "bgr24", b"L" * 24) is None
    assert buffer.update(1, 100.051, 4, 2, "bgr24", b"R" * 24) is None
    # The left frame moves on; now the pair is within tolerance.
    assert buffer.update(0, 100.04, 4, 2, "bgr24", b"L" * 24) is not None


def test_sync_tolerance_is_inclusive():
    buffer = StereoSyncBuffer(2, sync_tolerance=0.05)
    assert buffer.update(0, 100.0, 4, 2, "bgr24", b"L" * 24) is None
    assert buffer.update(1, 100.05, 4, 2, "bgr24", b"R" * 24) is not None


def test_sync_rejects_mismatched_width_or_format():
    buffer = StereoSyncBuffer(2)
    assert buffer.update(0, 100.0, 4, 2, "bgr24", b"L" * 24) is None
    assert buffer.update(1, 100.0, 6, 2, "bgr24", b"R" * 36) is None
    assert buffer.update(1, 100.0, 4, 2, "rgb24", b"R" * 24) is None
    assert buffer.update(1, 100.0, 4, 2, "bgr24", b"R" * 24) is not None


def test_sync_three_topics():
    buffer = StereoSyncBuffer(3)
    assert buffer.update(0, 5.0, 2, 1, "gray", b"aa") is None
    assert buffer.update(1, 5.0, 2, 1, "gray", b"bb") is None
    assert buffer.update(2, 5.02, 2, 1, "gray", b"cc") == (2, 3, "gray", b"aabbcc")


def test_sync_validates_arguments():
    with pytest.raises(ValueError):
        StereoSyncBuffer(1)
    with pytest.raises(ValueError):
        StereoSyncBuffer(2, sync_tolerance=-0.1)
    buffer = StereoSyncBuffer(2)
    with pytest.raises(IndexError):
        buffer.update(2, 0.0, 1, 1, "gray", b"x")
    with pytest.raises(IndexError):
        buffer.update(-1, 0.0, 1, 1, "gray", b"x")


# ------------------------------------------------------- FrameSlot: raw frames


def test_frame_slot_put_with_format():
    slot = FrameSlot()
    assert slot.get_with_format() == (None, None, None, 0.0, 0)

    data = b"raw-frame"
    slot.put(data, 1.5, size=(1242, 375), pix_fmt="bgr24")
    assert slot.get_with_format() == (data, (1242, 375), "bgr24", 1.5, 1)
    # The old accessor still works and omits the format.
    assert slot.get() == (data, (1242, 375), 1.5, 1)


def test_frame_slot_keeps_jpeg_parsing_for_the_old_signature():
    slot = FrameSlot()
    data = make_jpeg(320, 240)
    slot.put(data, 2.0)
    assert slot.get_with_format() == (data, (320, 240), None, 2.0, 1)


def test_frame_slot_explicit_size_without_format():
    slot = FrameSlot()
    slot.put(b"x", 3.0, size=(2, 1))
    _, size, pix_fmt, _, _ = slot.get_with_format()
    assert size == (2, 1) and pix_fmt is None


def test_frame_slot_raw_bytes_are_not_parsed_as_jpeg():
    slot = FrameSlot()
    slot.put(b"\x00not-a-jpeg", 4.0, size=(10, 10), pix_fmt="gray")
    assert slot.get()[1] == (10, 10)


# ------------------------------------------------------- needs_graph_discovery


@pytest.mark.parametrize(
    "argv,expected",
    [
        ([], True),
        (["--ros-args", "-p", "topic:=/cam/image/compressed"], True),
        (["--ros-args", "-p", "input:=auto", "-p", "layout:=single"], True),
        (["--ros-args", "-p", "input:=raw"], False),
        (["--ros-args", "-p", "input:=compressed"], False),
        (["--ros-args", "-p", "layout:=vstack"], False),
        (["--ros-args", "--param", "INPUT:=RAW"], False),
        (["--ros-args", "-p", "input:=auto", "-p", "layout:=vstack"], False),
    ],
)
def test_needs_graph_discovery(argv, expected):
    assert needs_graph_discovery(argv) is expected
