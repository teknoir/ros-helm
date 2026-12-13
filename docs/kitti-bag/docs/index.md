# Kitti Bag Image

Container image holding a KITTI rosbag2 (`2011_09_26_drive_0059`, 37 s / 373 frames of colour stereo
cameras, Velodyne LiDAR, GPS/IMU oxts and TF; greyscale cameras omitted), used as an init `artifact`
to pre-load bag data into `/ros_ws/bags/kitti` for playback on edge devices.

- Repository: `ghcr.io/teknoir/ros-helm/kitti-bag`
- Dockerfile: `docker/bags/kitti-bag/Dockerfile` (build args `KITTI_DATE`, `KITTI_DRIVE`)
- Tags: immutable `sha-<8>` tags published by `.github/workflows/image-kitti-bag.yml`
- Platforms: `linux/amd64`, `linux/arm64`

## Use on an edge device

Reference it as an `artifacts` entry on a `ros` chart instance, then loop playback:

```yaml
instances:
  kitti-replay:
    name: kitti-replay
    commands:
      - ros2 bag play bags/kitti --loop --disable-keyboard-controls --read-ahead-queue-size 100
    artifacts:
      - name: kitti-bag
        image: ghcr.io/teknoir/ros-helm/kitti-bag
        tag: sha-<commit>
```

`metadata.yaml` inside `/ros_ws/bags/kitti` records `custom_data.kitti_date` and
`custom_data.kitti_drive` along with the topic list and duration.

See the [ROS2 HelmChart](../../ros2-helm/docs/index.md) docs for the full deployable manifest.

Reference: Teknoir Workshop 2 — Software Management and Helm Deployment Workflows.
