"""
warehouse_humanoid_ros2_teleop.py

Headless Isaac Sim standalone script that:
- Loads a scene (Simple Warehouse, or a flat grid for testing)
- Spawns a Unitree H1 via the shipped H1FlatTerrainPolicy locomotion policy
- Attaches an RGB camera (130 deg FOV) to the humanoid head
- Renders the route's fixed scene cameras (surveillance-style views) and publishes each
- Publishes sensor_msgs/msg/CompressedImage (JPEG) on ROS 2
- Subscribes to geometry_msgs/msg/Twist (cmd_vel) with rclpy and/or follows a
  patrol route (pure pursuit) from a YAML/JSON route file
- Publishes nav_msgs/msg/Odometry and the odom->base_link tf when available
- Accepts nav_msgs/msg/Path on --path-topic to replace the patrol waypoints
- Clamps/deadbands/slew-limits the command and resets the robot after a fall

Modes:
  teleop  (default without --route): drive with Twist on /humanoid/cmd_vel
  patrol  (default with --route):   follow the route waypoints

Run inside the Isaac Sim container:
  ./python.sh /ros_ws/teknoir-artifacts/nviros-humanoid/warehouse_humanoid_ros2_teleop.py \
      --mode patrol --route routes/example_patrol.yaml --scene flat_grid

See README.md in the example folder for all arguments and the route schema.
"""

import argparse
import math
import os
import socket
import sys
import time
import traceback

import cv2
import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from humanoid_control import (  # noqa: E402  (path set up above)
    CommandFilter,
    CommandLimits,
    FallDetector,
    FrameClock,
    RealTimePacer,
    RtfMeter,
)
from path_follower import PurePursuit, load_route, nearest_waypoint_index  # noqa: E402
from scene_cameras import (  # noqa: E402
    camera_orientation_wxyz,
    focal_length_mm as scene_focal_length_mm,  # the head camera already binds `focal_length_mm`
    forward_vector,
)
from scenes import scene_usd  # noqa: E402
from sim_metrics import (  # noqa: E402
    MetricsPublisher,
    SimTelemetry,
    route_position,
    tilt_degrees,
)

# -----------------------------------------------------------------------------
# Parse args (before SimulationApp: the render preset changes its config)
# -----------------------------------------------------------------------------
parser = argparse.ArgumentParser()
parser.add_argument("--cmd-vel-topic", default="/humanoid/cmd_vel", help="ROS2 Twist topic to subscribe to")
parser.add_argument("--image-topic", default="/humanoid/camera/image/compressed", help="ROS2 CompressedImage topic to publish")
parser.add_argument("--odom-topic", default="/humanoid/odom", help="ROS2 nav_msgs/Odometry topic to publish")
parser.add_argument("--path-topic", default="/humanoid/path", help="ROS2 nav_msgs/Path topic that replaces the patrol waypoints")
parser.add_argument("--frame-id", default="humanoid_camera_optical", help="frame_id in CompressedImage.header")
parser.add_argument("--width", type=int, default=960)
parser.add_argument("--height", type=int, default=540)
parser.add_argument("--publish-hz", type=float, default=10.0, help="Compressed image publish rate")
parser.add_argument("--jpeg-quality", type=int, default=75, help="JPEG quality (1-95 typical)")
parser.add_argument(
    "--mode",
    choices=("teleop", "patrol"),
    default=None,
    help="teleop or patrol; default: patrol when --route is given, else teleop",
)
parser.add_argument(
    "--route",
    default=None,
    help="patrol route YAML/JSON; relative paths resolve against this script's directory",
)
parser.add_argument(
    "--scene",
    choices=("full_warehouse", "flat_grid"),
    default="full_warehouse",
    help="full_warehouse or flat_grid (an empty grid, useful for route tuning)",
)
parser.add_argument("--start-x", type=float, default=-5.0)
parser.add_argument("--start-y", type=float, default=-5.0)
parser.add_argument("--start-yaw-deg", type=float, default=0.0)
parser.add_argument("--render-preset", choices=("fast", "quality"), default="fast")
parser.add_argument(
    "--camera-pitch-deg",
    type=float,
    default=20.0,
    help="camera mount pitch in degrees, positive looks down [default: 20]",
)
parser.add_argument(
    "--teleop-hold-s",
    type=float,
    default=3.0,
    help="how long any Twist (zero included) keeps teleop in control over patrol [s]",
)
parser.add_argument("--no-people", action="store_true", help="do not spawn the route's people")
parser.add_argument(
    "--no-scene-cameras", action="store_true", help="do not create the route's fixed scene cameras"
)
parser.add_argument(
    "--metrics-mqtt-host",
    default="",
    help="MQTT broker for platform metrics; empty (the default) disables metrics",
)
parser.add_argument("--metrics-mqtt-port", type=int, default=1883, help="metrics MQTT broker port")
parser.add_argument(
    "--metrics-topic",
    default="toe/state/sim/humanoid",
    help="MQTT topic for the Metrics document",
)
parser.add_argument(
    "--metrics-interval",
    type=float,
    default=5.0,
    help="republish the metrics every this many wall seconds (the platform keeps 90 s)",
)
parser.add_argument("--metrics-robot", default="", help="metrics label robot=<name>")
parser.add_argument("--metrics-node", default="", help="metrics label node=<name>")
parser.add_argument("--metrics-node-role", default="", help="metrics label node_role=<role>")
args, _unknown = parser.parse_known_args()
_ignored_args = [arg for arg in _unknown if not arg.startswith("--/")]  # "--/" = Kit settings
if _ignored_args:
    print(f"[args] warning: ignoring unknown arguments: {_ignored_args}")

mode = args.mode or ("patrol" if args.route else "teleop")

route = None
if args.route:
    route_path = args.route if os.path.isabs(args.route) else os.path.join(SCRIPT_DIR, args.route)
    route = load_route(route_path)
    print(f"[route] loaded {route_path}: {len(route.waypoints)} waypoints, "
          f"loop={route.loop}, speed={route.speed:.2f} m/s, {len(route.people)} people")

if mode == "patrol" and route is None:
    raise SystemExit("--mode patrol requires --route <file>")
if mode == "patrol" and route is not None and len(route.waypoints) < 2:
    raise SystemExit("the patrol route needs at least 2 waypoints")

# -----------------------------------------------------------------------------
# Isaac Sim must be imported AFTER SimulationApp is created
# -----------------------------------------------------------------------------
config = {
    "headless": True,
}
if args.render_preset == "fast":
    config["renderer"] = "RaytracedLighting"

from isaacsim import SimulationApp

simulation_app = SimulationApp(config)

import carb


def _set_setting(setter_name, key, value):
    settings = carb.settings.get_settings()
    try:
        getattr(settings, setter_name)(key, value)
    except Exception as exc:  # unknown key on this Isaac version only logs
        print(f"[render] could not set {key} ({setter_name}): {exc}")


def optimize_headless_render(preset):
    # /rtx/rendermode is a string setting ("RaytracedLighting", not an int)
    _set_setting("set_string", "/rtx/rendermode", "RaytracedLighting")

    # Keep the denoiser for smooth ray-traced lighting
    _set_setting("set_bool", "/rtx/denoising/enabled", True)

    # DLSS, max quality
    _set_setting("set_bool", "/rtx/post/dlss/enabled", True)
    _set_setting("set_int", "/rtx/post/dlss/execMode", 4)  # 4 = Max Quality

    # Disable VRS, foveated rendering and dynamic resolution
    _set_setting("set_bool", "/rtx/vrs/enabled", False)
    _set_setting("set_bool", "/rtx/vrs/foveated/enabled", False)
    _set_setting("set_bool", "/rtx/foveatedRendering/enabled", False)
    _set_setting("set_bool", "/rtx/post/foveatedRendering/enabled", False)
    _set_setting("set_bool", "/rtx/dynamicRes/enabled", False)

    # Ray-traced seams
    _set_setting("set_bool", "/rtx/reflections/enabled", False)

    if preset == "fast":
        _set_setting("set_bool", "/rtx/indirectDiffuse/enabled", False)
        _set_setting("set_bool", "/rtx/ambientOcclusion/enabled", False)
        _set_setting("set_bool", "/rtx/translucency/enabled", False)


# Enable required extensions (support both 5.x and older naming if present)
from isaacsim.core.utils.extensions import enable_extension


def _enable_first(ext_names):
    last_exc = None
    for ext in ext_names:
        try:
            enable_extension(ext)
            print(f"[isaac] enabled extension: {ext}")
            return ext
        except Exception as e:
            last_exc = e
    raise RuntimeError(f"Could not enable any of: {ext_names}. Last error: {last_exc}")


_enable_first(["isaacsim.ros2.bridge", "omni.isaac.ros2_bridge"])
_enable_first(["isaacsim.sensors.camera", "omni.isaac.sensor"])
_enable_first(["isaacsim.robot.policy.examples"])

simulation_app.update()

optimize_headless_render(args.render_preset)

# -----------------------------------------------------------------------------
# Isaac Sim / Omniverse imports
# -----------------------------------------------------------------------------
import omni.timeline
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom

import isaacsim.core.utils.numpy.rotations as rot_utils
import isaacsim.core.utils.prims as prim_utils
from isaacsim.core.api import World
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.storage.native import get_assets_root_path
from isaacsim.sensors.camera import Camera

# -----------------------------------------------------------------------------
# ROS 2 node: camera publisher, cmd_vel subscriber, odometry, path subscriber
# -----------------------------------------------------------------------------
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from geometry_msgs.msg import Twist

ROS_NAV_AVAILABLE = True
try:
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry, Path
    from tf2_msgs.msg import TFMessage
except Exception as _nav_exc:  # nav_msgs/tf2_msgs missing: keep the rest running
    ROS_NAV_AVAILABLE = False
    print(f"[ros] nav_msgs/tf2_msgs unavailable ({_nav_exc}); odometry, tf and Path input disabled")


def rgba_to_rgb_u8(rgba):
    """uint8 RGB from an Isaac RGBA frame; None when there is no frame."""
    if rgba is None or not hasattr(rgba, "shape") or rgba.size == 0:
        return None
    rgb = rgba[..., :3]

    # Make sure uint8 RGB
    if rgb.dtype != np.uint8:
        # Some pipelines return float in [0, 1]
        if np.nanmax(rgb) <= 1.0:
            rgb = (np.clip(rgb, 0.0, 1.0) * 255.0).astype(np.uint8)
        else:
            rgb = np.clip(rgb, 0.0, 255.0).astype(np.uint8)
    return rgb


class HumanoidRosNode(Node):
    """Camera publisher, Twist subscriber, odometry/tf publisher, Path subscriber."""

    def __init__(self, cmd_vel_topic, image_topic, odom_topic, path_topic, frame_id, jpeg_quality):
        super().__init__("isaac_sim_humanoid")
        self._jpeg_quality = int(jpeg_quality)

        # (publisher, frame_id) per handle; handle 0 is the head camera.
        self._image_pubs = []
        self.add_image_publisher(image_topic, frame_id)
        self._twist = (0.0, 0.0, 0.0)
        self._twist_wall = None
        self._pending_paths = []

        self.create_subscription(Twist, cmd_vel_topic, self._on_twist, 10)

        if ROS_NAV_AVAILABLE:
            self._odom_pub = self.create_publisher(Odometry, odom_topic, 10)
            self._tf_pub = self.create_publisher(TFMessage, "/tf", 10)
            self.create_subscription(Path, path_topic, self._on_path, 10)
        else:
            self._odom_pub = None
            self._tf_pub = None

    # -- inputs --------------------------------------------------------------
    def _on_twist(self, msg):
        twist = (float(msg.linear.x), float(msg.linear.y), float(msg.angular.z))
        if not all(math.isfinite(value) for value in twist):
            self.get_logger().warning(
                "ignoring Twist with non-finite fields", throttle_duration_sec=5.0
            )
            return
        self._twist = twist
        self._twist_wall = time.monotonic()

    def last_twist(self, max_age_s):
        """(vx, vy, wz, received_wall_monotonic) of the newest Twist, or None if stale."""
        if self._twist_wall is None:
            return None
        if (time.monotonic() - self._twist_wall) > float(max_age_s):
            return None
        return self._twist + (self._twist_wall,)

    def _on_path(self, msg):
        points = [(float(pose.pose.position.x), float(pose.pose.position.y)) for pose in msg.poses]
        if len(points) < 2:
            self.get_logger().warning(
                f"ignoring Path with {len(points)} poses (need >= 2)", throttle_duration_sec=5.0
            )
            return
        if not all(math.isfinite(px) and math.isfinite(py) for px, py in points):
            self.get_logger().warning(
                "ignoring Path with non-finite coordinates", throttle_duration_sec=5.0
            )
            return
        self._pending_paths.append(points)
        if len(self._pending_paths) > 4:
            del self._pending_paths[:-4]

    def take_path(self):
        """Most recent received Path (list of (x, y)), or None."""
        if not self._pending_paths:
            return None
        points = self._pending_paths[-1]
        self._pending_paths.clear()
        return points

    # -- outputs -------------------------------------------------------------
    def add_image_publisher(self, topic, frame_id) -> int:
        """Register another CompressedImage publisher; returns its handle."""
        publisher = self.create_publisher(CompressedImage, topic, qos_profile_sensor_data)
        self._image_pubs.append((publisher, frame_id))
        return len(self._image_pubs) - 1

    def publish_image(self, rgb_u8, handle=0):
        publisher, frame_id = self._image_pubs[handle]
        msg = CompressedImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame_id
        msg.format = "jpeg"

        # cv2 expects BGR, Isaac gives RGB
        bgr_u8 = cv2.cvtColor(rgb_u8, cv2.COLOR_RGB2BGR)
        success, encoded = cv2.imencode(
            ".jpg", bgr_u8, [int(cv2.IMWRITE_JPEG_QUALITY), self._jpeg_quality]
        )
        if success:
            msg.data = encoded.tobytes()
            publisher.publish(msg)

    def publish_odom(self, x, y, z, quat_wxyz, vx, vy, wz):
        if self._odom_pub is None:
            return
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"
        msg.child_frame_id = "base_link"
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = float(z)
        msg.pose.pose.orientation.x = float(quat_wxyz[1])
        msg.pose.pose.orientation.y = float(quat_wxyz[2])
        msg.pose.pose.orientation.z = float(quat_wxyz[3])
        msg.pose.pose.orientation.w = float(quat_wxyz[0])
        msg.twist.twist.linear.x = float(vx)
        msg.twist.twist.linear.y = float(vy)
        msg.twist.twist.angular.z = float(wz)
        self._odom_pub.publish(msg)

    def publish_tf(self, x, y, z, quat_wxyz):
        if self._tf_pub is None:
            return
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = "odom"
        transform.child_frame_id = "base_link"
        transform.transform.translation.x = float(x)
        transform.transform.translation.y = float(y)
        transform.transform.translation.z = float(z)
        transform.transform.rotation.x = float(quat_wxyz[1])
        transform.transform.rotation.y = float(quat_wxyz[2])
        transform.transform.rotation.z = float(quat_wxyz[3])
        transform.transform.rotation.w = float(quat_wxyz[0])
        msg = TFMessage()
        msg.transforms = [transform]
        self._tf_pub.publish(msg)


# -----------------------------------------------------------------------------
# Build the scene (environment + people + humanoid + camera)
# -----------------------------------------------------------------------------
assets_root = get_assets_root_path()
if not assets_root:
    raise RuntimeError(
        "get_assets_root_path() returned None/empty. "
        "Make sure Isaac Sim assets are installed and asset_root is configured."
    )

scene_path = scene_usd(assets_root, args.scene)
print(f"[isaac] loading scene {args.scene}: {scene_path}")
add_reference_to_stage(scene_path, "/World/Warehouse")

stage = omni.usd.get_context().get_stage()

# Static characters on the route (for the camera / NVR to detect). Placed before
# World.reset()/play; no animation.
if route is not None and not args.no_people and route.people:
    for index, person in enumerate(route.people):
        person_path = f"/World/People/{person.name}_{index}"
        person_usd = f"{assets_root}/Isaac/People/Characters/{person.name}/{person.name}.usd"
        # People are decorative: one that cannot be placed is skipped, never fatal.
        try:
            if Sdf.Layer.FindOrOpen(person_usd) is None:
                print(f"[people] warning: {person_usd} not found; skipping {person.name}")
                continue
            try:
                add_reference_to_stage(person_usd, person_path)
            except Exception as exc:
                print(f"[people] warning: could not add {person.name} from {person_usd}: {exc}")
                try:
                    stage.RemovePrim(person_path)
                except Exception:
                    pass
                continue
            person_prim = stage.GetPrimAtPath(person_path)
            if not person_prim or not person_prim.IsValid():
                print(f"[people] warning: {person_path} did not load from {person_usd}")
                continue
            # XformCommonAPI fails on prims that carry an orient op, so author the
            # xform ops directly (same Quatd -> Quatf conversion as the camera below).
            orient_d = Gf.Rotation(Gf.Vec3d(0.0, 0.0, 1.0), float(person.yaw_deg)).GetQuat()
            orient_f = Gf.Quatf(
                float(orient_d.GetReal()),
                Gf.Vec3f(
                    float(orient_d.GetImaginary()[0]),
                    float(orient_d.GetImaginary()[1]),
                    float(orient_d.GetImaginary()[2]),
                ),
            )
            xformable_person = UsdGeom.Xformable(person_prim)
            xformable_person.ClearXformOpOrder()
            xformable_person.AddTranslateOp().Set(Gf.Vec3d(float(person.x), float(person.y), 0.0))
            xformable_person.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(orient_f)
            print(
                f"[people] {person.name} at ({person.x:.2f}, {person.y:.2f}) "
                f"yaw {person.yaw_deg:.0f} deg -> {person_path}"
            )
        except Exception as exc:
            print(f"[people] warning: could not place {person.name}: {exc}")

# IMPORTANT: policy example uses a faster physics dt (matches the shipped example)
world = World(stage_units_in_meters=1.0, physics_dt=1 / 200, rendering_dt=8 / 200)

# Spawn H1 via the policy wrapper (this adds the robot USD and sets it up)
from isaacsim.robot.policy.examples.robots import H1FlatTerrainPolicy

H1_USD = assets_root + "/Isaac/Robots/Unitree/H1/h1.usd"

robot_prim_path = "/World/H1_0"
spawn_position = np.array([args.start_x, args.start_y, 1.05], dtype=np.float32)  # z avoids ground penetration
spawn_orientation = rot_utils.euler_angles_to_quats(
    np.array([0.0, 0.0, math.radians(args.start_yaw_deg)], dtype=np.float32), degrees=False
)
pose_fixup_needed = False
try:
    h1 = H1FlatTerrainPolicy(
        prim_path=robot_prim_path,
        name="H1_0",
        usd_path=H1_USD,
        position=spawn_position,
        orientation=spawn_orientation,
    )
except TypeError as exc:
    # This Isaac Sim version's wrapper only takes a position: set the full pose
    # after h1.initialize() instead (see on_physics_step).
    print(
        f"[isaac] warning: H1FlatTerrainPolicy did not accept an orientation ({exc}); "
        f"setting the spawn pose explicitly after initialize"
    )
    h1 = H1FlatTerrainPolicy(
        prim_path=robot_prim_path,
        name="H1_0",
        usd_path=H1_USD,
        position=spawn_position,
    )
    pose_fixup_needed = True

# The base pose is required for patrol steering and fall detection.
if not hasattr(h1.robot, "get_world_pose"):
    raise RuntimeError(
        "H1FlatTerrainPolicy.robot has no get_world_pose(); cannot read the base pose for "
        "patrol/fall detection. Check the policy wrapper API for this Isaac Sim version."
    )


def base_pose():
    """(x, y, z, (qw, qx, qy, qz)) of the H1 base in world coordinates."""
    try:
        position, orientation = h1.robot.get_world_pose()
    except Exception as exc:
        raise RuntimeError(f"h1.robot.get_world_pose() failed: {exc}") from exc
    pos = np.asarray(position, dtype=np.float64).reshape(-1)
    quat = np.asarray(orientation, dtype=np.float64).reshape(-1)
    if pos.size < 3 or quat.size < 4:
        raise RuntimeError(f"unexpected base pose: position={position!r} orientation={orientation!r}")
    return float(pos[0]), float(pos[1]), float(pos[2]), (
        float(quat[0]),
        float(quat[1]),
        float(quat[2]),
        float(quat[3]),
    )


def yaw_from_quat(quat_wxyz):
    w, x, y, z = quat_wxyz
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


_velocity_warned = False


def base_velocity():
    """Measured base (linear, angular) velocity in the world frame; zeros on failure."""
    global _velocity_warned
    try:
        v = np.asarray(h1.robot.get_linear_velocity(), dtype=np.float64).reshape(-1)
        w = np.asarray(h1.robot.get_angular_velocity(), dtype=np.float64).reshape(-1)
        if v.size < 3 or w.size < 3:
            raise ValueError(f"unexpected velocity shapes: {v.shape}, {w.shape}")
        return v, w
    except Exception as exc:
        if not _velocity_warned:
            print(f"[odom] warning: could not read the base velocity ({exc}); publishing zeros")
            _velocity_warned = True
        return np.zeros(3), np.zeros(3)


# -----------------------------------------------------------------------------
# Command filtering / patrol / fall detection state
# -----------------------------------------------------------------------------
cmd_limits = CommandLimits()
cmd_filter = CommandFilter(cmd_limits)
fall_detector = FallDetector()

pursuit = None
if route is not None:
    pursuit = PurePursuit(
        lookahead=1.0,
        gain=1.0,
        turn_in_place_deg=45.0,
        reach_radius=0.5,
        speed=route.speed,
        wz_max=cmd_limits.wz_max,
    )
    pursuit.set_path(route.waypoints, route.loop)

node = None  # HumanoidRosNode, created below (the physics callback guards for None)

base_command = np.zeros(3, dtype=np.float32)
last_cmd = (0.0, 0.0, 0.0)
active_mode = mode
falls = 0
first_step = True
reset_needed = False
patrol_rejoin = False
patrol_finished = False
policy_tick = 0
sim_time = 0.0  # simulation seconds, updated by the main loop (the callback reads it)
initial_joint_positions = None  # captured after the first h1.initialize()
fall_check_resume_t = 0.0  # no fall checks before this sim time (after a reset)
fall_times = []  # sim times of recent falls (last 60 s)
repeated_falls_warned = False

# Platform metrics (--metrics-mqtt-host): the model and publisher are created
# just before the run loop; the callbacks guard for None while they are off.
metrics_enabled = bool(args.metrics_mqtt_host)
telemetry = None  # SimTelemetry
publisher = None  # MetricsPublisher


def reset_robot():
    """Put the H1 back at its spawn pose.

    ``world.reset(True)`` does not restore the H1 (its SingleArticulation is not
    a World scene member), so the robot is reset directly. Each step is
    independent: one failure logs and the rest still run.
    """
    global reset_needed, last_cmd, patrol_rejoin, fall_check_resume_t

    joint_pos = getattr(h1, "default_pos", None)
    if joint_pos is None:
        joint_pos = initial_joint_positions

    try:
        h1.robot.set_world_pose(position=spawn_position, orientation=spawn_orientation)
    except Exception as exc:
        print(f"[fall] reset: set_world_pose failed: {exc}")
    if joint_pos is not None:
        try:
            h1.robot.set_joint_positions(joint_pos)
        except Exception as exc:
            print(f"[fall] reset: set_joint_positions failed: {exc}")
        try:
            h1.robot.set_joint_velocities(np.zeros_like(joint_pos))
        except Exception as exc:
            print(f"[fall] reset: set_joint_velocities failed: {exc}")
    try:
        h1.robot.set_linear_velocity(np.zeros(3))
    except Exception as exc:
        print(f"[fall] reset: set_linear_velocity failed: {exc}")
    try:
        h1.robot.set_angular_velocity(np.zeros(3))
    except Exception as exc:
        print(f"[fall] reset: set_angular_velocity failed: {exc}")

    # Clear the policy's action history so it does not replay the pre-fall command.
    for attribute in ("_previous_action", "action"):
        if hasattr(h1, attribute):
            try:
                getattr(h1, attribute)[:] = 0.0
            except Exception as exc:
                print(f"[fall] reset: could not zero h1.{attribute}: {exc}")
    if hasattr(h1, "_policy_counter"):
        try:
            h1._policy_counter = 0
        except Exception as exc:
            print(f"[fall] reset: could not reset h1._policy_counter: {exc}")

    cmd_filter.reset()
    base_command[:] = 0.0
    last_cmd = (0.0, 0.0, 0.0)
    patrol_rejoin = pursuit is not None
    reset_needed = False
    fall_check_resume_t = sim_time + 1.0

    if telemetry is not None:
        telemetry.on_reset()


def on_physics_step(step_size: float):
    """Runs every physics step (200 Hz): arbitrate, filter and apply the command."""
    global first_step, reset_needed, patrol_rejoin, patrol_finished
    global last_cmd, active_mode, falls, policy_tick, initial_joint_positions
    global fall_times, repeated_falls_warned

    if first_step:
        h1.initialize()
        first_step = False
        if pose_fixup_needed:
            try:
                h1.robot.set_world_pose(position=spawn_position, orientation=spawn_orientation)
            except Exception as exc:
                print(f"[isaac] warning: could not apply the spawn pose: {exc}")
        if initial_joint_positions is None:
            initial_joint_positions = np.array(h1.robot.get_joint_positions(), copy=True)
        return

    if reset_needed:
        # The main loop resets the robot after this step; do not drive it.
        return

    now = time.monotonic()

    pose = None
    if pursuit is not None and mode == "patrol":
        pose = base_pose()  # needed for steering (and reused for the fall check)

    # Teleop has authority for ANY Twist received within --teleop-hold-s (an
    # all-zero Twist included: it pauses patrol). The receive time stamps the
    # target, so the 0.5 s watchdog stops the robot after the last message while
    # patrol stays paused until the hold ends.
    twist = node.last_twist(args.teleop_hold_s) if node is not None else None
    if twist is not None:
        cmd_filter.set_target(twist[0], twist[1], twist[2], twist[3])
        active_mode = "teleop"
    elif pursuit is not None and mode == "patrol":
        if active_mode == "teleop":
            # Hand back from teleop: rejoin at the nearest waypoint.
            patrol_rejoin = True

        new_path = node.take_path() if node is not None else None
        if new_path is not None:
            # A Path is a loop only when its ends meet within the reach radius.
            path_loop = (
                math.hypot(new_path[0][0] - new_path[-1][0], new_path[0][1] - new_path[-1][1])
                <= pursuit.reach_radius
            )
            pursuit.set_path(new_path, path_loop)
            patrol_rejoin = True
            patrol_finished = False
            print(
                f"[patrol] route replaced by ROS Path ({len(new_path)} waypoints, loop={path_loop})"
            )

        x, y, _z, quat = pose
        if patrol_rejoin:
            index = nearest_waypoint_index(pursuit.points, x, y)
            pursuit.set_path(pursuit.points, pursuit.loop, start_index=index)
            patrol_rejoin = False
            print(f"[patrol] rejoined route at waypoint {index}")

        vx_cmd, wz_cmd, done = pursuit.step(x, y, yaw_from_quat(quat))
        if done and not patrol_finished:
            print("[patrol] route finished")
            patrol_finished = True
        cmd_filter.set_target(vx_cmd, 0.0, wz_cmd, now)
        active_mode = "patrol"
    else:
        cmd_filter.set_target(0.0, 0.0, 0.0, now)
        active_mode = mode

    if pursuit is None and node is not None and node.take_path() is not None:
        node.get_logger().warning(
            "Path input on --path-topic needs --route; ignoring", throttle_duration_sec=5.0
        )

    vx, vy, wz = cmd_filter.update(step_size, now)
    last_cmd = (vx, vy, wz)
    base_command[:] = (vx, vy, wz)
    h1.forward(step_size, base_command)

    # Fall check at the policy rate (every 4 physics steps = 50 Hz).
    policy_tick += 1
    if policy_tick % 4 == 0 and sim_time >= fall_check_resume_t:
        check = pose if pose is not None else base_pose()
        if fall_detector.is_fallen(check[2], check[3]):
            falls += 1
            if telemetry is not None:
                telemetry.on_fall(sim_time)
            fall_times[:] = [t for t in fall_times if sim_time - t <= 60.0]
            fall_times.append(sim_time)
            if len(fall_times) > 5:
                if not repeated_falls_warned:
                    print("[fall] repeated falls; check the route/terrain")
                    repeated_falls_warned = True
                if falls % 10 == 0:
                    print(f"[fall] detection #{falls}: base z={check[2]:.2f} m; resetting to start pose")
            else:
                print(f"[fall] detection #{falls}: base z={check[2]:.2f} m; resetting to start pose")
            cmd_filter.reset()
            base_command[:] = 0.0
            last_cmd = (0.0, 0.0, 0.0)
            reset_needed = True


world.reset()
world.add_physics_callback("policy_step", callback_fn=on_physics_step)

# -----------------------------------------------------------------------------
# Camera mount: child prim under the humanoid head so it follows head motion
# -----------------------------------------------------------------------------
humanoid_root_path = robot_prim_path
humanoid_prim = stage.GetPrimAtPath(humanoid_root_path)

if not humanoid_prim or not humanoid_prim.IsValid():
    print(f"[error] Prim not found or invalid: {humanoid_root_path}")
else:
    prim_count = sum(1 for _ in Usd.PrimRange(humanoid_prim))
    print(f"[humanoid] root: {humanoid_prim.GetPath()} ({prim_count} prims)")

cam_mount_parent = f"{robot_prim_path}/d435_rgb_module_link"
cam_mount_path = f"{cam_mount_parent}/eye_mount"

existing = stage.GetPrimAtPath(cam_mount_path)
if existing and existing.IsValid():
    print(f"[isaac] reusing existing prim: {cam_mount_path}")
else:
    prim_utils.create_prim(cam_mount_path, "Xform")
    print(f"[isaac] created prim: {cam_mount_path}")

# Always (re)set the local transform so reruns are deterministic
prim = stage.GetPrimAtPath(cam_mount_path)
xform_api = UsdGeom.XformCommonAPI(prim)

# Safely remove existing xform ops: delete properties, then clear op order
xformable = UsdGeom.Xformable(prim)
for op in xformable.GetOrderedXformOps():
    # Each xform op is a property on the prim; remove it by name
    prim.RemoveProperty(op.GetOpName())
# Also clear the authored order to avoid "incompatible xformable" warnings
xformable.ClearXformOpOrder()

# Set a clean local transform (meters)
xform_api.SetTranslate(Gf.Vec3d(0.03, 0.0, 0.02))
# No rotation on the mount: its axes are not x-forward (a +Y rotation here rolled the view). The pitch is
# applied in the camera's own frame below.
xform_api.SetRotate(Gf.Vec3f(0.0, 0.0, 0.0))
xform_api.SetScale(Gf.Vec3f(1.0, 1.0, 1.0))

# Camera init remains the same...
camera = Camera(
    prim_path=cam_mount_path + "/rgb",
    resolution=(args.width, args.height),
    frequency=max(args.publish_hz * 2.0, 1.0),  # faster than publish rate for freshness
)
camera.initialize()
for _ in range(3):
    world.step(render=False)
    world.render()

q = np.array([0.5, -0.5, 0.5, -0.5], dtype=np.float32)
qw, qx, qy, qz = float(q[0]), float(q[1]), float(q[2]), float(q[3])
q_gf = Gf.Quatf(qw, Gf.Vec3f(float(qx), float(qy), float(qz)))

# +90° roll using Gf.Rotation with Vec3d; then convert Quatd -> Quatf
angle_deg = float(-90.0)
roll_quat_d = Gf.Rotation(Gf.Vec3d(1.0, 0.0, 0.0), angle_deg).GetQuat()  # Quatd
roll_quat_f = Gf.Quatf(
    float(roll_quat_d.GetReal()),
    Gf.Vec3f(
        float(roll_quat_d.GetImaginary()[0]),
        float(roll_quat_d.GetImaginary()[1]),
        float(roll_quat_d.GetImaginary()[2]),
    ),
)

# Compose (order matters; this applies roll after current orientation)
q_fixed_gf = q_gf * roll_quat_f

# --camera-pitch-deg: rotate about the camera's own +Y (camera_axes="world": x forward, y left, z up).
# Composed on the right, so it is intrinsic: positive tilts the view down without rolling it.
pitch_quat_d = Gf.Rotation(Gf.Vec3d(0.0, 1.0, 0.0), float(args.camera_pitch_deg)).GetQuat()
pitch_quat_f = Gf.Quatf(
    float(pitch_quat_d.GetReal()),
    Gf.Vec3f(*(float(v) for v in pitch_quat_d.GetImaginary())),
)
q_fixed_gf = q_fixed_gf * pitch_quat_f

camera.set_local_pose(
    translation=[0.0, 0.0, 0.0],
    orientation=[
        float(q_fixed_gf.GetReal()),
        float(q_fixed_gf.GetImaginary()[0]),
        float(q_fixed_gf.GetImaginary()[1]),
        float(q_fixed_gf.GetImaginary()[2]),
    ],
    camera_axes="world",
)

w, h = args.width, args.height

target_fov_deg = 130.0

# ----------------------------------------------------------------------------------
# CRITICAL FIX: Do NOT use set_opencv_pinhole_properties for a 0-distortion camera!
# It forces a ray-traced physical lens model which causes severe noise at the edges.
# Instead, set the native USD focal length and horizontal aperture.
# ----------------------------------------------------------------------------------

# Use a standard 36mm full-frame sensor width
horizontal_aperture_mm = 36.0

# Calculate focal length for 130 degree FOV
focal_length_mm = (horizontal_aperture_mm / 2.0) / math.tan(math.radians(target_fov_deg) / 2.0)

camera.set_horizontal_aperture(horizontal_aperture_mm)
camera.set_vertical_aperture(horizontal_aperture_mm * (h / w))
camera.set_focal_length(focal_length_mm)

# Disable default cinematic post-processing that artificially adds noise/blur to edges
camera_prim = stage.GetPrimAtPath(cam_mount_path + "/rgb")
if camera_prim.IsValid():
    camera_prim.CreateAttribute("postProcess:chromaticAberration:chromaticAberrationEnabled", Sdf.ValueTypeNames.Bool).Set(False)
    camera_prim.CreateAttribute("postProcess:vignette:enabled", Sdf.ValueTypeNames.Bool).Set(False)
    camera_prim.CreateAttribute("postProcess:filmGrain:enabled", Sdf.ValueTypeNames.Bool).Set(False)


# -----------------------------------------------------------------------------
# Scene cameras: fixed wall-mounted views declared in the route file
# -----------------------------------------------------------------------------
class SceneCameraRuntime:
    """One route scene camera: its spec, Isaac camera and publish state."""

    def __init__(self, spec, camera, width, height, publish_hz):
        self.spec = spec
        self.camera = camera
        self.width = width
        self.height = height
        self.clock = FrameClock(max(float(publish_hz), 1e-6))
        self.handle = None  # publisher handle, assigned once the ROS node exists
        self.frames = 0  # frames published since the last stats line


scene_cameras = []
# Topics this script already uses: a scene camera on one of them would mix its images into
# the head camera's stream or put a CompressedImage publisher on a topic of another type.
reserved_topics = {args.image_topic, args.odom_topic, args.path_topic, args.cmd_vel_topic, "/tf"}
if route is not None and route.cameras and not args.no_scene_cameras:
    for spec in route.cameras:
        if spec.topic in reserved_topics:
            print(f"[scene-camera] warning: {spec.name} uses the reserved topic {spec.topic}; skipping")
            continue
        cam_width = spec.width if spec.width is not None else args.width
        cam_height = spec.height if spec.height is not None else args.height
        cam_hz = spec.publish_hz if spec.publish_hz is not None else args.publish_hz
        prim_path = f"/World/SceneCameras/{spec.name}"
        # Scene cameras are decorative telemetry: one that cannot be created is
        # skipped (and its half-created prim removed), never fatal.
        scene_camera = None
        try:
            # No `frequency`: FrameClock paces publishing and get_rgba() reads the latest frame. Isaac's
            # Camera rejects frequencies that do not divide the app's rate limit (e.g. 14 Hz at 60 Hz).
            scene_camera = Camera(prim_path=prim_path, resolution=(cam_width, cam_height))
            scene_camera.initialize()
            scene_camera.set_world_pose(
                position=[spec.x, spec.y, spec.z],
                orientation=list(camera_orientation_wxyz(spec.yaw_deg, spec.pitch_deg)),
                camera_axes="world",
            )
            scene_aperture_mm = 36.0
            scene_camera.set_horizontal_aperture(scene_aperture_mm)
            scene_camera.set_vertical_aperture(scene_aperture_mm * cam_height / cam_width)
            scene_camera.set_focal_length(scene_focal_length_mm(spec.fov_deg, scene_aperture_mm))
            scene_camera_prim = stage.GetPrimAtPath(prim_path)
            if scene_camera_prim.IsValid():
                scene_camera_prim.CreateAttribute("postProcess:chromaticAberration:chromaticAberrationEnabled", Sdf.ValueTypeNames.Bool).Set(False)
                scene_camera_prim.CreateAttribute("postProcess:vignette:enabled", Sdf.ValueTypeNames.Bool).Set(False)
                scene_camera_prim.CreateAttribute("postProcess:filmGrain:enabled", Sdf.ValueTypeNames.Bool).Set(False)
        except Exception as exc:
            print(f"[scene-camera] warning: could not create {spec.name} at {prim_path}: {exc}; skipping")
            if scene_camera is not None:
                try:
                    scene_camera.destroy()  # releases its render product
                except Exception:
                    pass
            try:
                stage.RemovePrim(prim_path)
            except Exception:
                pass
            continue

        scene_cameras.append(SceneCameraRuntime(spec, scene_camera, cam_width, cam_height, cam_hz))
        fx, fy, fz = forward_vector(spec.yaw_deg, spec.pitch_deg)
        print(
            f"[scene-camera] {spec.name} at ({spec.x:.2f}, {spec.y:.2f}, {spec.z:.2f}) "
            f"yaw {spec.yaw_deg:.0f} pitch {spec.pitch_deg:.0f} fov {spec.fov_deg:.0f} "
            f"looking ({fx:+.2f}, {fy:+.2f}, {fz:+.2f}) "
            f"{cam_width}x{cam_height} @ {cam_hz:g} Hz -> {spec.topic}"
        )

# -----------------------------------------------------------------------------
# Start ROS 2 node + run loop
# -----------------------------------------------------------------------------
rclpy.init(args=None)
node = HumanoidRosNode(
    cmd_vel_topic=args.cmd_vel_topic,
    image_topic=args.image_topic,
    odom_topic=args.odom_topic,
    path_topic=args.path_topic,
    frame_id=args.frame_id,
    jpeg_quality=args.jpeg_quality,
)
for scene_runtime in list(scene_cameras):
    try:
        scene_runtime.handle = node.add_image_publisher(
            scene_runtime.spec.topic, scene_runtime.spec.frame_id
        )
    except Exception as exc:  # e.g. a topic name ROS 2 rejects: skip the camera, never fatal
        print(f"[scene-camera] warning: no publisher for {scene_runtime.spec.name} on {scene_runtime.spec.topic}: {exc}; skipping")
        try:
            scene_runtime.camera.destroy()  # stop rendering a camera nobody publishes
        except Exception:
            pass
        scene_cameras.remove(scene_runtime)

timeline = omni.timeline.get_timeline_interface()
timeline.play()

physics_dt = world.get_physics_dt()

# Warm up: step physics (no render), then render a few frames
for _ in range(10):
    world.step(render=False)
for _ in range(3):
    world.render()

image_clock = FrameClock(max(args.publish_hz, 1e-6))
odom_clock = FrameClock(20.0)
pacer = RealTimePacer()
rtf_meter = RtfMeter(window_s=10.0)

# Sim metrics: a 20 Hz tick in sim time and a publish every --metrics-interval
# of wall time. Both are guarded in the run loop so they never stop or slow the
# physics loop; with no --metrics-mqtt-host none of this runs.
metrics_clock = FrameClock(20.0)
metrics_latest = {
    "x": 0.0,
    "y": 0.0,
    "z": 0.0,
    "yaw": 0.0,
    "tilt": 0.0,
    "speed": 0.0,
    "progress": 0.0,
    "cross": 0.0,
    "segment": 0,
}
metrics_frames = 0  # head frames published since the last snapshot
metrics_tick_failures = 0
metrics_snapshot_failures = 0
metrics_tick_warned = False
metrics_snapshot_warned = False
last_metrics_wall = time.monotonic()
last_segment = None
if metrics_enabled:
    telemetry = SimTelemetry()
    publisher = MetricsPublisher(
        args.metrics_mqtt_host,
        args.metrics_mqtt_port,
        args.metrics_topic,
        f"sim-humanoid-{socket.gethostname()}"[:23],
    )
    publisher.start()
    print(
        f"[metrics] publishing to mqtt://{args.metrics_mqtt_host}:{args.metrics_mqtt_port} "
        f"topic {args.metrics_topic} every {args.metrics_interval:g}s wall"
    )

sim_t = 0.0
frames_since_log = 0
last_log_wall = time.monotonic()

print("[isaac] running. Topics:")
print(f"  cmd_vel (Twist sub): {args.cmd_vel_topic}")
print(f"  camera (CompressedImage pub): {args.image_topic}")
for scene_runtime in scene_cameras:
    print(f"  scene camera {scene_runtime.spec.name} (CompressedImage pub): {scene_runtime.spec.topic}")
if ROS_NAV_AVAILABLE:
    print(f"  odometry (Odometry pub): {args.odom_topic}")
    print(f"  tf (odom -> base_link): /tf")
    print(f"  path (Path sub): {args.path_topic}")
print(f"  mode: {mode}  scene: {args.scene}  render-preset: {args.render_preset}")
print("CTRL+C to stop.")

try:
    while simulation_app.is_running():
        # Exactly one physics step per iteration: keep time accounting honest.
        world.step(render=False)
        sim_t += physics_dt
        sim_time = sim_t

        # A fall detected in the physics callback is reset here, outside the
        # callback (world.reset(True) does not restore the H1).
        if reset_needed:
            reset_robot()

        rclpy.spin_once(node, timeout_sec=0.0)

        head_due = image_clock.due(sim_t)
        scene_due = [scene_runtime for scene_runtime in scene_cameras if scene_runtime.clock.due(sim_t)]

        # One render draws every camera, so render once when any camera is due.
        if head_due or scene_due:
            world.render()

        if head_due:
            rgb = rgba_to_rgb_u8(camera.get_rgba())
            if rgb is not None:
                node.publish_image(rgb)
                frames_since_log += 1
                metrics_frames += 1
            image_clock.mark(sim_t)

        for scene_runtime in scene_due:
            rgb = rgba_to_rgb_u8(scene_runtime.camera.get_rgba())
            if rgb is not None:
                node.publish_image(rgb, scene_runtime.handle)
                scene_runtime.frames += 1
            # A camera with no frame still marks its clock (same as the head camera).
            scene_runtime.clock.mark(sim_t)

        if ROS_NAV_AVAILABLE and odom_clock.due(sim_t):
            bx, by, bz, bquat = base_pose()
            # Publish the measured velocity (world frame -> body frame), not the command.
            v, w = base_velocity()
            yaw = yaw_from_quat(bquat)
            vx_b = math.cos(yaw) * v[0] + math.sin(yaw) * v[1]
            vy_b = -math.sin(yaw) * v[0] + math.cos(yaw) * v[1]
            node.publish_odom(bx, by, bz, bquat, vx_b, vy_b, w[2])
            node.publish_tf(bx, by, bz, bquat)
            odom_clock.mark(sim_t)

        # Metrics pose/route tick at 20 Hz sim time (independent of ROS).
        if metrics_enabled and metrics_clock.due(sim_t):
            try:
                mx, my, mz, mquat = base_pose()
                mv, _mw = base_velocity()
                mspeed = math.hypot(float(mv[0]), float(mv[1]))
                msegment = pursuit.segment_index if pursuit is not None else 0
                if pursuit is not None:
                    mprogress, mcross, _mroute_len = route_position(
                        pursuit.points, pursuit.loop, msegment, mx, my
                    )
                    # The follower wraps from the last segment back to 0 once per lap.
                    if pursuit.loop and last_segment == len(pursuit.points) - 1 and msegment == 0:
                        telemetry.on_loop(sim_t)
                else:
                    mprogress, mcross = 0.0, 0.0
                last_segment = msegment
                telemetry.on_tick(sim_t, mx, my, mspeed, mcross)
                metrics_latest.update(
                    x=mx,
                    y=my,
                    z=mz,
                    yaw=yaw_from_quat(mquat),
                    tilt=tilt_degrees(mquat),
                    speed=mspeed,
                    progress=mprogress,
                    cross=mcross,
                    segment=msegment,
                )
            except Exception:
                metrics_tick_failures += 1
                if not metrics_tick_warned:
                    traceback.print_exc()
                    metrics_tick_warned = True
            finally:
                metrics_clock.mark(sim_t)

        # Pace: never let simulation time outrun wall time.
        wall_t = time.monotonic()
        sleep_s = pacer.sleep_needed(sim_t, wall_t)
        if sleep_s > 0.0:
            time.sleep(min(sleep_s, 0.05))

        rtf = rtf_meter.update(sim_t, wall_t)
        if wall_t - last_log_wall >= 10.0:
            window = wall_t - last_log_wall
            rtf_text = f"{rtf:.2f}" if rtf is not None else "n/a"
            waypoint_text = str(pursuit.segment_index) if pursuit is not None else "-"
            scene_text = ""
            if scene_cameras:
                scene_text = " scene=" + ",".join(
                    f"{scene_runtime.spec.name}:{scene_runtime.frames / window:.1f}"
                    for scene_runtime in scene_cameras
                )
            metrics_text = f" metrics={publisher.sent}" if publisher is not None else ""
            print(
                f"[stats] t={sim_t:7.1f}s rtf={rtf_text} "
                f"img={frames_since_log / window:4.1f}fps mode={active_mode} "
                f"cmd=({last_cmd[0]:+.2f},{last_cmd[1]:+.2f},{last_cmd[2]:+.2f}) "
                f"wp={waypoint_text} falls={falls}{metrics_text}{scene_text}"
            )
            frames_since_log = 0
            for scene_runtime in scene_cameras:
                scene_runtime.frames = 0
            last_log_wall = wall_t

        # Publish the Metrics document every --metrics-interval of wall time.
        if metrics_enabled and (wall_t - last_metrics_wall) >= args.metrics_interval:
            try:
                elapsed = wall_t - last_metrics_wall
                image_fps = (metrics_frames / elapsed) if elapsed > 1e-6 else 0.0
                rows = telemetry.snapshot(
                    sim_t=sim_t,
                    x=metrics_latest["x"],
                    y=metrics_latest["y"],
                    yaw=metrics_latest["yaw"],
                    z=metrics_latest["z"],
                    tilt_deg=metrics_latest["tilt"],
                    speed_mps=metrics_latest["speed"],
                    cmd_vx=last_cmd[0],
                    mode=active_mode,
                    reset_needed=reset_needed,
                    patrol_finished=patrol_finished,
                    segment_index=metrics_latest["segment"],
                    progress_percent=metrics_latest["progress"],
                    cross_track_m=metrics_latest["cross"],
                    rtf=rtf,
                    image_fps=image_fps,
                    recent_falls_60s=len(fall_times),
                )
                publisher.submit(
                    telemetry.document(
                        rows,
                        {
                            "robot": args.metrics_robot,
                            "node": args.metrics_node,
                            "node_role": args.metrics_node_role,
                        },
                    )
                )
            except Exception:
                metrics_snapshot_failures += 1
                if not metrics_snapshot_warned:
                    traceback.print_exc()
                    metrics_snapshot_warned = True
            finally:
                # Also after a failure: try again next interval, not on every physics step.
                metrics_frames = 0
                last_metrics_wall = wall_t

except KeyboardInterrupt:
    pass
finally:
    if publisher is not None:
        try:
            publisher.close()
        except Exception:
            pass

    try:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
    except Exception:
        pass

    simulation_app.close()
