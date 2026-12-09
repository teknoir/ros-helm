import json
import re
import socket
import threading
import time

import pytest

from sim_metrics import (
    MetricsPublisher,
    SimTelemetry,
    encode_connect,
    encode_publish,
    encode_remaining_length,
    route_position,
    tilt_degrees,
)

METRIC_ID_PATTERN = re.compile(r"^[a-zA-Z_:][a-zA-Z0-9_:]*$")


# -- helpers -----------------------------------------------------------------
def _snapshot(telemetry, **overrides):
    params = dict(
        sim_t=0.0,
        x=0.0,
        y=0.0,
        yaw=0.0,
        z=1.05,
        tilt_deg=0.0,
        speed_mps=0.0,
        cmd_vx=0.0,
        mode="patrol",
        reset_needed=False,
        patrol_finished=False,
        segment_index=0,
        progress_percent=0.0,
        cross_track_m=0.0,
        rtf=1.0,
        image_fps=10.0,
        recent_falls_60s=0,
    )
    params.update(overrides)
    return telemetry.snapshot(**params)


def _value(rows, metric_id, **label_match):
    values = [
        value
        for mid, labels, value, _description in rows
        if mid == metric_id and all(labels.get(key) == want for key, want in label_match.items())
    ]
    assert len(values) == 1, f"{metric_id} {label_match}: {values}"
    return values[0]


def _current_mode(rows):
    active = [
        labels["mode"]
        for mid, labels, value, _description in rows
        if mid == "robot_mode" and value == 1.0
    ]
    assert len(active) == 1, active
    return active[0]


def _recv_exact(sock, count):
    chunks = []
    remaining = count
    while remaining > 0:
        chunk = sock.recv(remaining)
        if not chunk:
            raise ConnectionError("closed")
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


def _recv_packet(sock):
    """(fixed-header byte, body) of one MQTT packet."""
    header = _recv_exact(sock, 1)[0]
    length = 0
    multiplier = 1
    while True:
        byte = _recv_exact(sock, 1)[0]
        length += (byte & 0x7F) * multiplier
        if not byte & 0x80:
            break
        multiplier *= 128
    body = _recv_exact(sock, length) if length else b""
    return header, body


def _listening_socket(backlog=1):
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("127.0.0.1", 0))
    server.listen(backlog)
    return server


# -- MQTT encoding -------------------------------------------------------------
@pytest.mark.parametrize(
    "value,expected",
    [
        (0, b"\x00"),
        (127, b"\x7f"),
        (128, b"\x80\x01"),
        (16383, b"\xff\x7f"),
        (16384, b"\x80\x80\x01"),
        (268435455, b"\xff\xff\xff\x7f"),
    ],
)
def test_encode_remaining_length(value, expected):
    assert encode_remaining_length(value) == expected


@pytest.mark.parametrize("value", [-1, 268435456])
def test_encode_remaining_length_out_of_range(value):
    with pytest.raises(ValueError):
        encode_remaining_length(value)


def test_encode_connect_exact_bytes():
    assert encode_connect("abc", 60) == b"\x10\x0f\x00\x04MQTT\x04\x02\x00\x3c\x00\x03abc"


def test_encode_publish_exact_bytes():
    assert encode_publish("a/b", b"hi") == b"\x30\x07\x00\x03a/bhi"


# -- MetricsPublisher ----------------------------------------------------------
def test_publisher_publishes_to_local_server():
    server = _listening_socket()
    port = server.getsockname()[1]
    topic = "toe/state/sim/humanoid"
    got = {}
    publish_seen = threading.Event()
    release = threading.Event()

    def serve():
        try:
            server.settimeout(5.0)
            conn, _addr = server.accept()
            conn.settimeout(5.0)
            got["connect_header"], got["connect_body"] = _recv_packet(conn)
            conn.sendall(b"\x20\x02\x00\x00")
            got["publish_header"], got["publish_body"] = _recv_packet(conn)
            publish_seen.set()
            release.wait(5.0)
            conn.close()
        except Exception as exc:  # surfaced by the assertions below
            got["error"] = exc
        finally:
            server.close()

    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    publisher = MetricsPublisher("127.0.0.1", port, topic, "test-humanoid")
    try:
        publisher.start()
        publisher.submit(b'{"x":1}')
        assert publish_seen.wait(5.0), got.get("error")
        assert "error" not in got

        assert got["connect_header"] == 0x10
        assert got["connect_body"][:7] == b"\x00\x04MQTT\x04"
        assert got["publish_header"] == 0x30
        body = got["publish_body"]
        topic_bytes = topic.encode()
        assert body[:2] == len(topic_bytes).to_bytes(2, "big")
        assert body[2 : 2 + len(topic_bytes)] == topic_bytes
        assert body[2 + len(topic_bytes) :] == b'{"x":1}'

        deadline = time.monotonic() + 5.0
        while publisher.sent < 1 and time.monotonic() < deadline:
            time.sleep(0.01)
        assert publisher.connected is True
        assert publisher.sent == 1
    finally:
        release.set()
        publisher.close()
        thread.join(5.0)


def test_publisher_without_server_does_not_block():
    probe = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    probe.bind(("127.0.0.1", 0))
    port = probe.getsockname()[1]
    probe.close()

    publisher = MetricsPublisher(
        "127.0.0.1", port, "a/b", "test-humanoid", connect_timeout_s=1.0, max_backoff_s=2.0
    )
    try:
        publisher.start()
        start = time.monotonic()
        publisher.submit(b"{}")
        assert time.monotonic() - start < 0.5
        start = time.monotonic()
        publisher.close()
        assert time.monotonic() - start < 3.0
    finally:
        publisher.close()


def test_publisher_retries_after_refused_connack():
    server = _listening_socket(backlog=2)
    port = server.getsockname()[1]
    retried = threading.Event()
    stop = threading.Event()
    got = {}

    def serve():
        try:
            server.settimeout(5.0)
            for attempt in range(2):
                conn, _addr = server.accept()
                conn.settimeout(5.0)
                _recv_packet(conn)  # CONNECT
                conn.sendall(b"\x20\x02\x00\x05")  # refused: not authorised
                if attempt == 1:
                    retried.set()
                    stop.wait(5.0)
                conn.close()
        except Exception as exc:
            got["error"] = exc
        finally:
            server.close()

    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    publisher = MetricsPublisher(
        "127.0.0.1", port, "a/b", "test-humanoid", connect_timeout_s=1.0, max_backoff_s=2.0
    )
    try:
        publisher.start()
        assert retried.wait(5.0), got.get("error")
        assert "error" not in got
        assert publisher.connected is False
        assert publisher.sent == 0
    finally:
        publisher.close()
        stop.set()
        thread.join(5.0)


# -- route geometry ------------------------------------------------------------
SQUARE = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]


def test_route_position_first_segment():
    progress, cross_track, length = route_position(SQUARE, True, 0, 5.0, 1.0)
    assert progress == pytest.approx(12.5)
    assert cross_track == pytest.approx(1.0)
    assert length == pytest.approx(40.0)


def test_route_position_closing_segment():
    progress, cross_track, length = route_position(SQUARE, True, 3, 0.0, 5.0)
    assert progress == pytest.approx(87.5)
    assert cross_track == pytest.approx(0.0)
    assert length == pytest.approx(40.0)


def test_route_position_clamps_segment_index():
    high = route_position(SQUARE, True, 10, 0.0, 5.0)
    low = route_position(SQUARE, True, -3, 5.0, 1.0)
    assert high[0] == pytest.approx(87.5)
    assert low[0] == pytest.approx(12.5)


def test_route_position_too_few_points():
    assert route_position([], True, 0, 0.0, 0.0) == (0.0, 0.0, 0.0)
    assert route_position([(1.0, 2.0)], True, 0, 0.0, 0.0) == (0.0, 0.0, 0.0)


def test_route_position_without_loop_excludes_closing_segment():
    progress, cross_track, length = route_position(SQUARE, False, 0, 5.0, 1.0)
    assert length == pytest.approx(30.0)
    assert progress == pytest.approx(100.0 * 5.0 / 30.0)
    assert cross_track == pytest.approx(1.0)


def test_route_position_projection_is_clamped_to_the_segment():
    # Past the end of segment 0: the projection is its end point.
    progress, cross_track, _length = route_position(SQUARE, True, 0, 12.0, 0.0)
    assert progress == pytest.approx(25.0)
    assert cross_track == pytest.approx(2.0)


# -- tilt ----------------------------------------------------------------------
def test_tilt_identity_is_zero():
    assert tilt_degrees((1.0, 0.0, 0.0, 0.0)) == pytest.approx(0.0)


def test_tilt_ninety_degrees_about_x():
    half = 0.5 ** 0.5
    assert tilt_degrees((half, half, 0.0, 0.0)) == pytest.approx(90.0)


# -- SimTelemetry: energy model and counters -----------------------------------
def test_battery_drains_over_one_sim_hour():
    telemetry = SimTelemetry()
    dt = 0.05
    steps = int(3600.0 / dt)
    speed = 0.7
    x = 0.0
    for index in range(steps + 1):
        telemetry.on_tick(index * dt, x, 0.0, speed, 0.0)
        x += speed * dt
    assert telemetry.soc == pytest.approx(100.0 - (120.0 + 300.0 * 0.7) / 864.0 * 100.0, abs=0.1)
    assert telemetry.soc == pytest.approx(100.0 - 38.19, abs=0.1)
    assert telemetry.distance_m == pytest.approx(2520.0, rel=0.001)


def test_jump_over_two_meters_adds_no_distance():
    telemetry = SimTelemetry()
    telemetry.on_tick(0.0, 0.0, 0.0, 0.0, 0.0)
    telemetry.on_tick(0.05, 3.0, 0.0, 0.0, 0.0)
    assert telemetry.distance_m == 0.0


def test_loop_swaps_the_battery_below_twenty_percent():
    telemetry = SimTelemetry()
    telemetry.soc = 25.0
    telemetry.on_loop(10.0)
    assert telemetry.loops == 1
    assert telemetry.swaps == 0
    assert telemetry.soc == pytest.approx(25.0)

    telemetry.soc = 19.0
    telemetry.on_loop(20.0)
    assert telemetry.loops == 2
    assert telemetry.swaps == 1
    assert telemetry.soc == pytest.approx(100.0)

    rows = _snapshot(telemetry)
    assert _value(rows, "robot_battery_swaps_total") == 1
    assert _value(rows, "robot_route_loops_total") == 2


def test_reset_counter():
    telemetry = SimTelemetry()
    telemetry.on_reset()
    telemetry.on_reset()
    assert _value(_snapshot(telemetry), "robot_resets_total") == 2


# -- SimTelemetry: mode --------------------------------------------------------
def test_mode_patrol_and_teleop_and_idle():
    telemetry = SimTelemetry()
    assert _current_mode(_snapshot(telemetry, mode="patrol")) == "PATROL"
    assert _current_mode(_snapshot(telemetry, mode="teleop")) == "TELEOP"
    assert _current_mode(_snapshot(telemetry, mode="idle")) == "IDLE"


def test_mode_done_when_patrol_finished():
    telemetry = SimTelemetry()
    assert _current_mode(_snapshot(telemetry, patrol_finished=True)) == "DONE"


def test_mode_recovering_when_reset_needed():
    telemetry = SimTelemetry()
    assert _current_mode(_snapshot(telemetry, reset_needed=True)) == "RECOVERING"


def test_mode_recovering_for_two_seconds_after_a_reset():
    telemetry = SimTelemetry()
    telemetry.on_tick(10.0, 0.0, 0.0, 0.0, 0.0)
    telemetry.on_reset()
    assert _current_mode(_snapshot(telemetry, sim_t=11.0)) == "RECOVERING"
    assert _current_mode(_snapshot(telemetry, sim_t=12.0)) == "RECOVERING"
    assert _current_mode(_snapshot(telemetry, sim_t=13.0)) != "RECOVERING"


def test_one_mode_row_is_one_and_the_rest_zero():
    telemetry = SimTelemetry()
    rows = _snapshot(telemetry, mode="patrol")
    mode_values = [value for mid, _labels, value, _desc in rows if mid == "robot_mode"]
    assert sorted(mode_values) == [0.0, 0.0, 0.0, 0.0, 1.0]
    modes = [labels["mode"] for mid, labels, _value_, _desc in rows if mid == "robot_mode"]
    assert sorted(modes) == ["DONE", "IDLE", "PATROL", "RECOVERING", "TELEOP"]


# -- SimTelemetry: faults ------------------------------------------------------
def test_fall_fault_lasts_thirty_seconds():
    telemetry = SimTelemetry()
    telemetry.on_fall(10.0)
    assert _value(_snapshot(telemetry, sim_t=39.9), "robot_fault_active", fault="FALL") == 1.0
    assert _value(_snapshot(telemetry, sim_t=40.5), "robot_fault_active", fault="FALL") == 0.0


def test_repeated_falls_fault_above_five_in_a_minute():
    telemetry = SimTelemetry()
    assert _value(
        _snapshot(telemetry, recent_falls_60s=6), "robot_fault_active", fault="REPEATED_FALLS"
    ) == 1.0
    assert _value(
        _snapshot(telemetry, recent_falls_60s=5), "robot_fault_active", fault="REPEATED_FALLS"
    ) == 0.0


def test_sim_slow_fault_only_for_a_known_low_rtf():
    telemetry = SimTelemetry()
    assert _value(_snapshot(telemetry, rtf=0.7), "robot_fault_active", fault="SIM_SLOW") == 1.0
    assert _value(_snapshot(telemetry, rtf=1.0), "robot_fault_active", fault="SIM_SLOW") == 0.0
    assert _value(_snapshot(telemetry, rtf=None), "robot_fault_active", fault="SIM_SLOW") == 0.0


def test_faults_active_is_the_sum_of_the_faults():
    telemetry = SimTelemetry()
    telemetry.on_fall(10.0)
    rows = _snapshot(telemetry, sim_t=11.0, rtf=0.7, recent_falls_60s=6)
    assert _value(rows, "robot_faults_active") == 3.0


# -- SimTelemetry: quality -----------------------------------------------------
def test_quality_is_one_hundred_without_samples():
    telemetry = SimTelemetry()
    assert _value(_snapshot(telemetry), "robot_task_quality_percent") == pytest.approx(100.0)


def test_quality_penalises_constant_cross_track():
    telemetry = SimTelemetry()
    for index in range(20):
        telemetry.on_tick(index * 0.05, 0.0, 0.0, 0.5, 0.25)
    assert _value(_snapshot(telemetry, sim_t=1.0), "robot_task_quality_percent") == pytest.approx(50.0)


def test_quality_penalises_falls():
    telemetry = SimTelemetry()
    telemetry.on_fall(0.0)
    assert _value(_snapshot(telemetry, sim_t=1.0), "robot_task_quality_percent") == pytest.approx(80.0)


def test_quality_never_goes_below_zero():
    telemetry = SimTelemetry()
    for index in range(20):
        telemetry.on_tick(index * 0.05, 0.0, 0.0, 0.0, 5.0)
    for fall in range(3):
        telemetry.on_fall(float(fall))
    assert _value(_snapshot(telemetry, sim_t=2.0), "robot_task_quality_percent") == 0.0


# -- SimTelemetry: document ----------------------------------------------------
def test_document_uses_compact_json():
    telemetry = SimTelemetry()
    labels = {"robot": "vision-station-01", "node": "teknoir-master", "node_role": "vision"}
    raw = telemetry.document([("robot_speed_mps", {}, 0.71, "")], labels)
    assert raw == (
        b'{"apiVersion":"teknoir.org/v1","kind":"Metrics","metadata":{"name":"SimHumanoid"},'
        b'"spec":{"metrics":[{"metricId":"robot_speed_mps","description":"",'
        b'"labels":{"robot":"vision-station-01","node":"teknoir-master","node_role":"vision"},'
        b'"value":0.71}]}}'
    )


def test_document_has_the_metrics_shape():
    telemetry = SimTelemetry()
    rows = _snapshot(telemetry)
    labels = {"robot": "vision-station-01", "node": "teknoir-master", "node_role": "vision"}
    raw = telemetry.document(rows, labels)

    document = json.loads(raw.decode("utf-8"))
    assert document["apiVersion"] == "teknoir.org/v1"
    assert document["kind"] == "Metrics"
    assert document["metadata"] == {"name": "SimHumanoid"}
    metrics = document["spec"]["metrics"]
    assert len(metrics) == len(rows)

    first = metrics[0]
    assert set(first) == {"metricId", "description", "labels", "value"}
    assert first["metricId"] == "robot_pose_x"
    assert first["labels"] == {
        "robot": "vision-station-01",
        "node": "teknoir-master",
        "node_role": "vision",
        "frame": "world",
    }
    assert isinstance(first["value"], float)


def test_document_drops_empty_identity_labels():
    telemetry = SimTelemetry()
    document = json.loads(
        telemetry.document(_snapshot(telemetry), {"robot": "", "node": "teknoir-master"}).decode()
    )
    assert document["spec"]["metrics"][0]["labels"] == {"node": "teknoir-master", "frame": "world"}


def test_document_sanitises_label_values():
    telemetry = SimTelemetry()
    document = json.loads(telemetry.document(_snapshot(telemetry), {"robot": "a b"}).decode())
    assert document["spec"]["metrics"][0]["labels"]["robot"] == "a_b"


def test_document_rejects_a_reserved_label_name():
    telemetry = SimTelemetry()
    with pytest.raises(ValueError):
        telemetry.document(_snapshot(telemetry), {"app": "x"})


def test_every_metric_id_matches_the_regex():
    telemetry = SimTelemetry()
    rows = _snapshot(telemetry)
    for metric_id, _labels, _value_, _description in rows:
        assert METRIC_ID_PATTERN.match(metric_id), metric_id


def test_real_time_factor_is_omitted_when_unknown():
    telemetry = SimTelemetry()
    ids = [row[0] for row in _snapshot(telemetry, rtf=None)]
    assert "robot_sim_real_time_factor" not in ids
    assert "robot_sim_real_time_factor" in [row[0] for row in _snapshot(telemetry, rtf=1.0)]
