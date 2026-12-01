# ros-rtsp-bridge

ROS 2 Jazzy node that republishes a JPEG `sensor_msgs/CompressedImage` topic as
an H.264 RTSP stream, so an NVR (DeepStream, mediamtx, VLC, ...) can record it
and run object detection on it. Typical use: the humanoid robot's camera only
publishes ROS images over DDS, and the recorder expects RTSP.

The node keeps only the latest frame, repeats it at a constant rate, encodes
with `ffmpeg` and publishes over RTSP/TCP (UDP RTSP would drop packets through
NAT and on lossy links). If ffmpeg dies it is restarted with an exponential
backoff (1, 2, 4, 8, 10 s); a resolution change restarts it immediately.

Image: `ghcr.io/teknoir/ros-helm/ros-rtsp-bridge:sha-<8>`

## Parameters

All parameters are plain ROS parameters (`-p name:=value`).

| Parameter | Default | Meaning |
|---|---|---|
| `topic` | `/humanoid/camera/image/compressed` | `sensor_msgs/CompressedImage` to subscribe to (best effort, `qos_profile_sensor_data`). Only JPEG frames are used. |
| `rtsp_url` | `rtsp://mediamtx:8554/humanoid-cam` | Destination. Must start with `rtsp://` or `rtsps://`. |
| `fps` | `10.0` | Output frame rate. The last frame is repeated when no new frame arrived. |
| `bitrate` | `2M` | Target/max bitrate (`-b:v` / `-maxrate`); bufsize is 2x. `ffmpeg` syntax: `2M`, `1500k`, ... |
| `encoder` | `libx264` | `libx264` (software; also gets `-preset`/`-tune zerolatency`), `h264_nvenc` on NVIDIA hosts, or another H.264 encoder. |
| `preset` | `veryfast` | x264 preset. Ignored for non-x264 encoders. |
| `threads` | `2` | Encoder threads. |
| `keyint` | `0` | Keyframe interval in frames. `0` = `2 * fps` (two keyframes per second). |
| `width` | `0` | Output width. `0` keeps the source size. Set together with `height` to scale. |
| `height` | `0` | Output height. `0` keeps the source size. |
| `stale_timeout` | `5.0` | Warn (once per stale period) when the topic has published nothing for this many seconds. The last frame keeps being repeated. |

The node logs received/written fps, restarts, current frame size and the ffmpeg
pid every 30 s, and every ffmpeg stderr line at warn level. It exits cleanly on
SIGINT/SIGTERM (ffmpeg terminated, then killed after 3 s).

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

Notes:

- The chart joins `commands` into one shell script and passes it to the image's
  entrypoint, which sources ROS and runs `bash -c`. Keep the whole
  `python3 -m ... --ros-args ...` invocation on one line (or several lines in
  the list, they are concatenated).
- The image needs no extra mounts; `ffmpeg` is installed in the image.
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
ffprobe -rtsp_transport tcp -show_streams rtsp://mediamtx:8554/humanoid-cam
# expect: codec_name=h264, width/height, r_frame_rate ≈ fps

ffplay -rtsp_transport tcp rtsp://mediamtx:8554/humanoid-cam   # needs a display
```

A quick look at the container log should show `ffmpeg (pid N)` start-up, then
every 30 s a line like
`received 10.02 fps, written 10.00 fps, restarts 0, frame 1280x720, ffmpeg pid 42`.
`restarts` above 0 means ffmpeg is being restarted (publisher unreadable, wrong
URL, encoder missing); the full ffmpeg stderr tail is logged with each restart.

## Development

The logic that can be tested without ROS lives in `ros_rtsp_bridge/core.py`
(standard library only). Run the unit tests with:

```bash
uvx pytest -q tests
```

Building the container (needs the private base image):

```bash
docker build -t ghcr.io/teknoir/ros-helm/ros-rtsp-bridge:dev .
```
