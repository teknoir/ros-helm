# ros-rtsp-bridge

ROS 2 Jazzy node that republishes a `sensor_msgs/CompressedImage` (JPEG) or
`sensor_msgs/Image` (raw) topic as an H.264 RTSP stream, so an NVR (DeepStream,
mediamtx, VLC, ...) can record it and run object detection on it. Typical use:
the robot's camera only publishes ROS images over DDS, and the recorder expects
RTSP.

The node keeps only the latest frame, repeats it at a constant rate, encodes
with `ffmpeg` and publishes over RTSP/TCP (UDP RTSP would drop packets through
NAT and on lossy links). If ffmpeg dies it is restarted with an exponential
backoff (1, 2, 4, 8, 10 s); a size or encoding change restarts it immediately.

Image: `ghcr.io/teknoir/ros-helm/ros-rtsp-bridge:sha-<8>`

The same image also ships `ros_metrics_bridge` (see below): a general ROS 2 ->
Teknoir `Metrics` MQTT bridge.

## Parameters

All parameters are plain ROS parameters (`-p name:=value`).

| Parameter | Default | Meaning |
|---|---|---|
| `topic` | `/humanoid/camera/image/compressed` | Single topic to subscribe to. Ignored when `topics` is set. |
| `topics` | `[""]` | Topic list, e.g. `"topics:=['/a/image_raw','/b/image_raw']"`. Empty entries are dropped; when nothing is left `topic` is used. |
| `input` | `auto` | `auto`, `raw` (`sensor_msgs/Image`) or `compressed` (`sensor_msgs/CompressedImage`, JPEG only). `auto` uses `raw` directly for `layout:=vstack`, otherwise reads the topic type from the ROS graph (enabling `ROS_SUPER_CLIENT=TRUE` automatically when `ROS_DISCOVERY_SERVER` is set). |
| `layout` | `single` | `single` (exactly one topic) or `vstack` (2+ raw topics stacked top to bottom, paired by header stamp). `vstack` needs raw topics of equal width and encoding. |
| `sync_tolerance` | `0.05` | `vstack`: max header-stamp difference (seconds) between the stacked frames. |
| `reliability` | `best_effort` | `best_effort` (`qos_profile_sensor_data`, as before) or `reliable` (`QoSProfile(RELIABLE, KEEP_LAST, depth=5)`). Use `reliable` for large raw frames over UDP. |
| `rtsp_url` | `rtsp://mediamtx:8554/humanoid-cam` | Destination. Must start with `rtsp://` or `rtsps://`. |
| `fps` | `10.0` | Output frame rate. The last frame is repeated when no new frame arrived. |
| `bitrate` | `2M` | Target/max bitrate (`-b:v` / `-maxrate`); bufsize is 2x. `ffmpeg` syntax: `2M`, `1500k`, ... |
| `encoder` | `libx264` | `libx264` (software; also gets `-preset`/`-tune zerolatency`), `h264_nvenc` on NVIDIA hosts, or another H.264 encoder. |
| `preset` | `veryfast` | x264 preset. Ignored for non-x264 encoders. |
| `threads` | `2` | Encoder threads. |
| `keyint` | `0` | Keyframe interval in frames. `0` = `2 * fps` (two keyframes per second). |
| `width` | `0` | Output width. `0` keeps the source size. Set together with `height` to scale. |
| `height` | `0` | Output height. `0` keeps the source size. |
| `stale_timeout` | `5.0` | Warn (once per stale period) when no topic has published for this many seconds. The last frame keeps being repeated. |

## Raw topics and stereo stacking

`input:=raw` takes `sensor_msgs/Image` topics. These encodings are accepted and
mapped straight to the ffmpeg rawvideo pixel format: `bgr8`->`bgr24`,
`rgb8`->`rgb24`, `mono8`->`gray`, `bgra8`->`bgra`, `rgba8`->`rgba`. Any other
encoding is dropped with a throttled error naming it. Row padding (`step` wider
than `width * bytes`) is removed; a truncated or inconsistent buffer is dropped.

With `layout:=vstack` two or more raw topics are stacked into one frame: the
output is the concatenation of the buffers, top to bottom. Frames are paired by
their `header.stamp` within `sync_tolerance`; an unpaired frame waits for its
partner and the last complete pair keeps repeating. Frames of different width or
encoding are never stacked.

**Run the bridge in the publisher's pod for raw topics.** A raw 1242x750
`bgr8` frame is 2.8 MB; two of them per tick must not cross the network unless
DDS shared memory does. Colocating the bridge with the publisher (same pod, same
node or `emptyDir` on `/dev/shm`) keeps the heavy frames local and only the
encoded H.264 leaves over RTSP.

### Even sizes

x264 requires even dimensions. Unless `width`/`height` are set (then
`scale=` is used), the command always adds `-vf
crop=trunc(iw/2)*2:trunc(ih/2)*2:0:0`: it drops at most one row or column and is
a no-op for even frames, so an odd height such as 1242x375 encodes instead of
failing with `height not divisible by 2`.

### Example: KITTI stereo replay

```bash
python3 -m ros_rtsp_bridge.bridge --ros-args \
  -r __node:=kitti_stereo_bridge \
  -p "topics:=['/kitti/camera_color_left/image_raw','/kitti/camera_color_right/image_raw']" \
  -p layout:=vstack -p input:=raw -p reliability:=reliable \
  -p rtsp_url:=rtsp://mediamtx:8554/kitti-stereo \
  -p fps:=10.0 -p bitrate:=3M
```

The output is 1242x750, a 1.66:1 stereo pair of 1242x375 frames.

## `ros_metrics_bridge`

A second module in the same image publishes the platform's `robot_*` metrics
from standard ROS sensor topics over MQTT. It is not KITTI-specific: any ROS 2
robot can run it.

```bash
python3 -m ros_metrics_bridge.node --ros-args \
  -p speed_topic:=/kitti/oxts/gps/vel \
  -p fix_topic:=/kitti/oxts/gps/fix \
  -p imu_topic:=/kitti/oxts/imu \
  -p pointcloud_topic:=/kitti/velo/pointcloud \
  -p "rate_topics:=['left=/kitti/camera_color_left/camera_info','right=/kitti/camera_color_right/camera_info']" \
  -p bag_dir:=bags/kitti -p task:=replay-kitti-2011_09_26-0059
```

It publishes a Teknoir `Metrics` V1 document (`apiVersion: teknoir.org/v1`,
`kind: Metrics`, `metadata.name: RosMetrics`) as compact JSON over MQTT 3.1.1
QoS 0, every `interval` seconds. The MQTT client is stdlib (the image has no
paho-mqtt). Labels `robot`, `node`, `node_role` come from the parameters or
`TEKNOIR_ROBOT`, `TEKNOIR_NODE`, `TEKNOIR_NODE_ROLE`; an empty one is omitted.
Label values are reduced to `[A-Za-z0-9_.:/-]`.

| Parameter | Default | Meaning |
|---|---|---|
| `mqtt_host` | `mqtt.kube-system.svc.cluster.local` | Broker host. |
| `mqtt_port` | `1883` | Broker port. |
| `mqtt_topic` | `toe/state/ros/kitti` | Publish topic. |
| `client_id` | `ros-metrics-bridge` | MQTT client id. |
| `document_name` | `RosMetrics` | `metadata.name` of the document. |
| `interval` | `5.0` | Publish period in seconds. |
| `stale_after` | `3.0` | A configured topic silent for longer than this raises `DATA_STALE`. |
| `reliability` | `best_effort` | `best_effort` (matches both best-effort sensor drivers and reliable publishers) or `reliable` (use for large rosbag topics like PointCloud2 over reliable playback). |
| `speed_topic` | `""` | `geometry_msgs/TwistStamped` or `nav_msgs/Odometry` (auto-detected from the graph). Speed is `hypot(linear.x, linear.y)`. |
| `fix_topic` | `""` | `sensor_msgs/NavSatFix`. |
| `imu_topic` | `""` | `sensor_msgs/Imu`. |
| `pointcloud_topic` | `""` | `sensor_msgs/PointCloud2`. |
| `lidar_nearest_every` | `5` | Run the nearest-return scan every Nth sweep; `0` disables it. |
| `rate_topics` | `[""]` | `name=topic` pairs; the message rate of each topic is published as `robot_camera_fps{camera=name}`. Any message type. |
| `bag_dir` | `""` | rosbag2 directory; `metadata.yaml` gives the start and length for task progress, replay speed and loop count. |
| `task` | `""` | Task name for `robot_task_progress_percent{task}` (needs `bag_dir`). |
| `robot`, `node_name`, `node_role` | `""` | Labels; fall back to the `TEKNOIR_*` environment. |

Series (only those whose source produced data, plus `robot_mode`,
`robot_faults_active` and `robot_fault_active{fault="DATA_STALE"}`):

| Series | Source |
|---|---|
| `robot_speed_mps` | speed topic |
| `robot_mode{mode="DRIVING"\|"STOPPED"\|"IDLE"}` | speed >= 0.3 m/s, below, or no data |
| `robot_task_progress_percent{task}` | bag stamp against `metadata.yaml` start/length |
| `robot_pose_x`, `robot_pose_y` `{frame="enu-start"}` | metres east/north of the loop's first fix |
| `robot_pose_theta{frame="enu-start"}`, `sensor_imu_yaw_rad`, `robot_yaw_rate_rps`, `robot_pitch_degrees`, `robot_roll_degrees` | IMU |
| `robot_distance_travelled_meters_total` | speed integrated over wall time |
| `robot_replay_loops_total` | bag stamps jumping back |
| `robot_replay_real_time_factor` | bag seconds per wall second |
| `robot_gps_latitude_degrees`, `robot_gps_longitude_degrees`, `robot_gps_altitude_meters` | NavSatFix |
| `robot_camera_fps{camera}` | rate of each `rate_topics` entry |
| `robot_lidar_scan_fps`, `robot_lidar_points`, `robot_lidar_nearest_ahead_meters` | PointCloud2 |
| `robot_faults_active`, `robot_fault_active{fault="DATA_STALE"}` | a configured topic went silent |

`robot_lidar_nearest_ahead_meters` is the nearest return in a 2 m wide, 1.5 m
high corridor straight ahead (`3 < x < 60`; `x_min = 3` clears the ego
vehicle's own hood). The PointCloud2 is read through a numpy structured view
that honours the real `point_step` and byte order, so an 18-byte Velodyne point
works as well as a 32-byte one.

A bag loop (stamps jumping back more than one second) increments
`robot_replay_loops_total`, resets the ENU origin to the next fix and restarts
the real-time-factor sample, so a loop never corrupts the reported replay speed.

## ROS chart instance

Add an entry to the `instances` list of the teknoir `ros` chart (see
`example-values.yaml` in the chart repo):

```yaml
instances:
  - name: rtsp-bridge
    image:
      repository: ghcr.io/teknoir/ros-helm/ros-rtsp-bridge
      tag: sha-<8>
    commands:
      - python3 -m ros_rtsp_bridge.bridge --ros-args -p topic:=/humanoid/camera/image/compressed -p rtsp_url:=rtsp://mediamtx:8554/humanoid-cam -p fps:=10.0
```

A KITTI replay pod runs the bag player, the bridge and the metrics bridge
together; when one exits the container exits and Kubernetes restarts it:

```bash
trap 'kill 0' EXIT
ros2 bag play bags/kitti --loop --disable-keyboard-controls --read-ahead-queue-size 100 &
python3 -m ros_rtsp_bridge.bridge --ros-args -r __node:=kitti_stereo_bridge \
  -p "topics:=['/kitti/camera_color_left/image_raw','/kitti/camera_color_right/image_raw']" \
  -p layout:=vstack -p reliability:=reliable \
  -p rtsp_url:=rtsp://mediamtx:8554/kitti-stereo -p fps:=10.0 -p bitrate:=3M &
python3 -m ros_metrics_bridge.node --ros-args -p speed_topic:=/kitti/oxts/gps/vel \
  -p fix_topic:=/kitti/oxts/gps/fix -p imu_topic:=/kitti/oxts/imu \
  -p pointcloud_topic:=/kitti/velo/pointcloud -p bag_dir:=bags/kitti \
  -p task:=replay-kitti-2011_09_26-0059 &
wait -n
```

Notes:

- The chart joins `commands` into one shell script and passes it to the image's
  entrypoint, which sources ROS and runs `bash -c`. Keep each
  `python3 -m ... --ros-args ...` invocation on one line (or several lines in
  the list, they are concatenated).
- The image needs no extra mounts; `ffmpeg` is installed in the image. Set the
  pod's DDS to shared memory (`fastddsBuiltinTransports: DEFAULT`) and a
  memory-backed `emptyDir` on `/dev/shm`: the heavy raw topics then stay inside
  the container.
- Image pull policy is `IfNotPresent`, so re-tagging the same `sha-<8>` is a
  no-op: roll out a new tag instead.

## mediamtx

The bridge *publishes* to mediamtx, so the path must accept a publisher (the
default) and must not be an existing source such as a rewritten URL or a file.
In mediamtx `mediamtx.yml`:

```yaml
rtsp: yes
rtspAddress: :8554
# mediamtx >= 1.0
pathDefaults:
  source: publisher
  # If authentication is enabled, either allow anonymous publishing on this
  # path or set publish credentials:
  # publishUser: bridge
  # publishPass: <secret>
paths:
  all_others: {}   # let any path be published by any client (older configs)
```

With authentication enabled, pass the credentials in the URL
(`rtsp://bridge:<secret>@mediamtx:8554/humanoid-cam`). The container image is
built with the `rtsps://` scheme supported as well.

The NVR / DeepStream side then pulls `rtsp://mediamtx:8554/humanoid-cam` like
any other camera. Use TCP transport there too (DeepStream's `rtsp_uri` and
GStreamer `rtspsrc` default to UDP; prefix with `rtsp_transport=tcp` in the URI
query if needed).

## Checking the stream

From any pod or host that can reach mediamtx:

```bash
ffprobe -rtsp_transport tcp -show_streams rtsp://mediamtx:8554/kitti-stereo
# expect: codec_name=h264, width/height, r_frame_rate ≈ fps

ffplay -rtsp_transport tcp rtsp://mediamtx:8554/kitti-stereo   # needs a display
```

A quick look at the container log should show `ffmpeg (pid N)` start-up, then
every 30 s a line like
`received 9.70 fps, written 10.00 fps, restarts 0, frame 1242x750, ffmpeg pid 42`.
`restarts` above 0 means ffmpeg is being restarted (publisher unreadable, wrong
URL, encoder missing); the full ffmpeg stderr tail is logged with each restart.

Check the metrics document from any pod that can reach the broker:

```bash
mosquitto_sub -h mqtt.kube-system.svc.cluster.local -v -t toe/state/ros/kitti
```

## Development

The logic that can be tested without ROS lives in `ros_rtsp_bridge/core.py`
(standard library only) and `ros_metrics_bridge/{core,mqtt}.py` (stdlib, numpy,
PyYAML; no rclpy). Run the unit tests with:

```bash
uvx --with numpy --with pyyaml pytest -q tests
```

Never import `cv2` in either module: the base image ships NumPy 2.5.5, where
OpenCV fails to import in this environment.

Building the container (needs the private base image):

```bash
docker build -t ghcr.io/teknoir/ros-helm/ros-rtsp-bridge:dev .
```
