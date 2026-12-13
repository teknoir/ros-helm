#!/usr/bin/env python3
"""ROS 2 node that publishes Teknoir metrics from standard sensor topics.

One handler per message type, switched on by naming its topic: speed
(``TwistStamped`` or ``Odometry``), ``NavSatFix``, ``Imu``, ``PointCloud2``,
plus the message rate of arbitrary topics and rosbag2 replay progress.  The
result is a ``teknoir.org/v1`` ``Metrics`` document on MQTT (QoS 0).

Not KITTI-specific: any ROS 2 robot can run it.

Run with::

    python3 -m ros_metrics_bridge.node --ros-args \\
        -p speed_topic:=/kitti/oxts/gps/vel \\
        -p fix_topic:=/kitti/oxts/gps/fix \\
        -p imu_topic:=/kitti/oxts/imu \\
        -p pointcloud_topic:=/kitti/velo/pointcloud \\
        -p "rate_topics:=['left=/kitti/camera_color_left/camera_info','right=/kitti/camera_color_right/camera_info']" \\
        -p bag_dir:=/opt/teknoir/ros/kitti_ws/bags/kitti \\
        -p task:=replay-kitti-2011_09_26-0059
"""

from __future__ import annotations

import os
import signal
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import Imu, NavSatFix, PointCloud2

from ros_metrics_bridge.core import (
    RosMetricsState,
    lidar_nearest_ahead,
    load_bag_metadata,
    parse_rate_topics,
)
from ros_metrics_bridge.mqtt import MetricsPublisher, build_metrics_document

SPEED_MSGTYPES = ("geometry_msgs/msg/TwistStamped", "nav_msgs/msg/Odometry")
RELIABILITIES = ("best_effort", "reliable")
DISCOVERY_PERIOD_SEC = 0.5


def _stamp(message) -> float:
    stamp = message.header.stamp
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class RosMetricsBridge(Node):
    """Publish ``robot_*`` metrics from ROS sensor topics over MQTT."""

    def __init__(self) -> None:
        super().__init__("ros_metrics_bridge")

        self.declare_parameter("mqtt_host", "mqtt.kube-system.svc.cluster.local")
        self.declare_parameter("mqtt_port", 1883)
        self.declare_parameter("mqtt_topic", "toe/state/ros/kitti")
        self.declare_parameter("client_id", "ros-metrics-bridge")
        self.declare_parameter("document_name", "RosMetrics")
        self.declare_parameter("interval", 5.0)
        self.declare_parameter("stale_after", 3.0)
        self.declare_parameter("reliability", "best_effort")
        self.declare_parameter("speed_topic", "")
        self.declare_parameter("fix_topic", "")
        self.declare_parameter("imu_topic", "")
        self.declare_parameter("pointcloud_topic", "")
        self.declare_parameter("lidar_nearest_every", 5)
        self.declare_parameter("rate_topics", [""])
        self.declare_parameter("bag_dir", "")
        self.declare_parameter("task", "")
        self.declare_parameter("robot", "")
        self.declare_parameter("node_name", "")
        self.declare_parameter("node_role", "")

        host = str(self.get_parameter("mqtt_host").value)
        port = int(self.get_parameter("mqtt_port").value)
        self._topic = str(self.get_parameter("mqtt_topic").value)
        client_id = str(self.get_parameter("client_id").value)
        self._document_name = str(self.get_parameter("document_name").value)
        self._interval = float(self.get_parameter("interval").value)
        stale_after = float(self.get_parameter("stale_after").value)
        reliability = str(self.get_parameter("reliability").value).strip().lower()
        self._speed_topic = str(self.get_parameter("speed_topic").value).strip()
        fix_topic = str(self.get_parameter("fix_topic").value).strip()
        imu_topic = str(self.get_parameter("imu_topic").value).strip()
        pointcloud_topic = str(self.get_parameter("pointcloud_topic").value).strip()
        self._lidar_nearest_every = int(
            self.get_parameter("lidar_nearest_every").value
        )
        rate_value = self.get_parameter("rate_topics").value
        if isinstance(rate_value, str):
            rate_value = [rate_value]
        self._rate_entries = parse_rate_topics(rate_value or [])
        bag_dir = str(self.get_parameter("bag_dir").value).strip()
        task = str(self.get_parameter("task").value).strip()

        if self._interval <= 0:
            raise ValueError(f"interval must be > 0, got {self._interval!r}")
        if stale_after < 0:
            raise ValueError(f"stale_after must be >= 0, got {stale_after!r}")
        if not 1 <= port <= 65535:
            raise ValueError(f"mqtt_port out of range: {port}")
        if reliability not in RELIABILITIES:
            raise ValueError(
                f"reliability must be one of {RELIABILITIES}, got {reliability!r}"
            )
        if self._lidar_nearest_every < 0:
            raise ValueError("lidar_nearest_every must be >= 0")

        self._labels = {
            "robot": self._identity("robot", "TEKNOIR_ROBOT"),
            "node": self._identity("node_name", "TEKNOIR_NODE"),
            "node_role": self._identity("node_role", "TEKNOIR_NODE_ROLE"),
        }

        metadata = load_bag_metadata(bag_dir) if bag_dir else None
        if bag_dir and metadata is None:
            self.get_logger().warning(
                f"No usable rosbag2 metadata in {bag_dir}; progress, replay "
                "speed and loop count stay off"
            )

        self._state = RosMetricsState(
            stale_after=stale_after,
            started_at=time.monotonic(),
            bag_metadata=metadata,
            task=task,
            bag_configured=bool(bag_dir),
            speed=bool(self._speed_topic),
            fix=bool(fix_topic),
            imu=bool(imu_topic),
            pointcloud=bool(pointcloud_topic),
            rate_names=[name for name, _topic in self._rate_entries],
        )

        if reliability == "reliable":
            self._qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST,
                depth=5,
            )
        else:
            self._qos = qos_profile_sensor_data

        self._subs: list = []
        self._discovery_timer = None
        self._speed_subscribed = False
        self._rate_subscribed: set[str] = set()
        self._sweeps = 0

        self._publisher = MetricsPublisher(host, port, self._topic, client_id)
        self._publisher.start()

        if fix_topic:
            self._subs.append(
                self.create_subscription(NavSatFix, fix_topic, self._on_fix, self._qos)
            )
        if imu_topic:
            self._subs.append(
                self.create_subscription(Imu, imu_topic, self._on_imu, self._qos)
            )
        if pointcloud_topic:
            self._subs.append(
                self.create_subscription(
                    PointCloud2, pointcloud_topic, self._on_pointcloud, self._qos
                )
            )

        if self._discovery_pending():
            self._discovery_timer = self.create_timer(
                DISCOVERY_PERIOD_SEC, self._discover
            )

        self._timer = self.create_timer(self._interval, self._publish)
        self._stop_event = threading.Event()

        self.get_logger().info(
            f"Publishing {self._document_name} to {host}:{port} {self._topic} "
            f"every {self._interval:g}s; labels "
            f"{ {key: value for key, value in self._labels.items() if value} }"
        )

    # ------------------------------------------------------------- parameters

    def _identity(self, param_name: str, env_name: str) -> str:
        value = str(self.get_parameter(param_name).value).strip()
        if value:
            return value
        return str(os.environ.get(env_name, "")).strip()

    # -------------------------------------------------------------- discovery

    def _discovery_pending(self) -> bool:
        speed_pending = bool(self._speed_topic) and not self._speed_subscribed
        rates_pending = any(
            name not in self._rate_subscribed for name, _topic in self._rate_entries
        )
        return speed_pending or rates_pending

    def _discover(self) -> None:
        """Subscribe to topics whose message type is only known from the graph."""
        graph: dict[str, set[str]] = {}
        for name, types in self.get_topic_names_and_types():
            graph.setdefault(name, set()).update(types)

        if self._speed_topic and not self._speed_subscribed:
            types = graph.get(self._speed_topic) or set()
            if "geometry_msgs/msg/TwistStamped" in types:
                self._subs.append(
                    self.create_subscription(
                        TwistStamped, self._speed_topic, self._on_twist, self._qos
                    )
                )
                self._speed_subscribed = True
            elif "nav_msgs/msg/Odometry" in types:
                self._subs.append(
                    self.create_subscription(
                        Odometry, self._speed_topic, self._on_odometry, self._qos
                    )
                )
                self._speed_subscribed = True
            elif types:
                self.get_logger().warning(
                    f"Speed topic {self._speed_topic} has unsupported type "
                    f"{sorted(types)} (need {' or '.join(SPEED_MSGTYPES)})",
                    throttle_duration_sec=30.0,
                )

        for name, topic in self._rate_entries:
            if name in self._rate_subscribed:
                continue
            types = graph.get(topic)
            if not types:
                continue
            type_str = sorted(types)[0]
            try:
                message_class = get_message(type_str)
            except (AttributeError, ImportError, ValueError) as exc:
                self.get_logger().error(
                    f"Cannot import message type {type_str} of {topic}: {exc}",
                    throttle_duration_sec=30.0,
                )
                continue
            self._subs.append(
                self.create_subscription(
                    message_class, topic, self._rate_callback(name), self._qos
                )
            )
            self._rate_subscribed.add(name)

        if not self._discovery_pending():
            timer, self._discovery_timer = self._discovery_timer, None
            if timer is not None:
                timer.cancel()
        elif (
            os.environ.get("ROS_DISCOVERY_SERVER")
            and os.environ.get("ROS_SUPER_CLIENT", "").strip().upper() != "TRUE"
        ):
            self.get_logger().warning(
                "Waiting for speed/rate topics in ROS graph; with ROS_DISCOVERY_SERVER "
                "graph discovery needs ROS_SUPER_CLIENT=TRUE",
                throttle_duration_sec=30.0,
            )

    def _rate_callback(self, name: str):
        def _on_message(_message) -> None:
            self._state.on_rate_topic(name, time.monotonic())

        return _on_message

    # --------------------------------------------------------------- handlers

    def _on_twist(self, message: TwistStamped) -> None:
        linear = message.twist.linear
        self._state.on_speed(
            _stamp(message), time.monotonic(), linear.x, linear.y, linear.z
        )

    def _on_odometry(self, message: Odometry) -> None:
        linear = message.twist.twist.linear
        self._state.on_speed(
            _stamp(message), time.monotonic(), linear.x, linear.y, linear.z
        )

    def _on_fix(self, message: NavSatFix) -> None:
        self._state.on_fix(
            _stamp(message),
            time.monotonic(),
            message.latitude,
            message.longitude,
            message.altitude,
        )

    def _on_imu(self, message: Imu) -> None:
        orientation = message.orientation
        self._state.on_imu(
            _stamp(message),
            time.monotonic(),
            orientation.x,
            orientation.y,
            orientation.z,
            orientation.w,
            message.angular_velocity.z,
        )

    def _on_pointcloud(self, message: PointCloud2) -> None:
        now = time.monotonic()
        nearest = None
        nearest_computed = False
        self._sweeps += 1
        if (
            self._lidar_nearest_every > 0
            and self._sweeps % self._lidar_nearest_every == 0
        ):
            try:
                nearest = lidar_nearest_ahead(
                    message.data,
                    message.width,
                    message.height,
                    message.point_step,
                    [
                        (field.name, field.offset, field.datatype)
                        for field in message.fields
                    ],
                    bool(message.is_bigendian),
                )
                nearest_computed = True
            except Exception as exc:  # a bad sweep must not kill the node
                self.get_logger().warning(
                    f"Nearest-return scan failed: {exc}", throttle_duration_sec=60.0
                )
        self._state.on_pointcloud(
            _stamp(message),
            now,
            int(message.width) * int(message.height),
            nearest,
            nearest_computed=nearest_computed,
        )

    # ---------------------------------------------------------------- publish

    def _publish(self) -> None:
        try:
            rows = self._state.snapshot(time.monotonic())
            payload = build_metrics_document(
                rows, self._labels, name=self._document_name
            )
        except Exception as exc:  # never kill the timer on a bad sample
            self.get_logger().error(
                f"Cannot build the metrics document: {exc}",
                throttle_duration_sec=60.0,
            )
            return
        self._publisher.submit(payload)
        self.get_logger().debug(
            f"Submitted {len(rows)} metric rows to {self._topic}"
        )

    # --------------------------------------------------------------- shutdown

    def request_stop(self) -> None:
        self._stop_event.set()

    @property
    def stop_requested(self) -> bool:
        return self._stop_event.is_set()

    def shutdown(self) -> None:
        timer, self._discovery_timer = self._discovery_timer, None
        if timer is not None:
            timer.cancel()
        self._publisher.close()


def main(args=None) -> int:
    if (
        os.environ.get("ROS_DISCOVERY_SERVER")
        and os.environ.get("ROS_SUPER_CLIENT", "").strip().upper() != "TRUE"
    ):
        os.environ["ROS_SUPER_CLIENT"] = "TRUE"
    rclpy.init(args=args)
    node = None
    try:
        try:
            node = RosMetricsBridge()
        except (ValueError, RuntimeError) as exc:
            rclpy.logging.get_logger("ros_metrics_bridge").fatal(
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
