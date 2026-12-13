FROM ghcr.io/teknoir/ros-helm/ros2:sha-a41e0307

# ffmpeg is the only extra runtime dependency (H.264 encoding + RTSP muxer).
RUN apt-get update \
    && apt-get install -y --no-install-recommends ffmpeg \
    && rm -rf /var/lib/apt/lists/*

COPY ros_rtsp_bridge /opt/ros-rtsp-bridge/ros_rtsp_bridge
COPY ros_metrics_bridge /opt/ros-rtsp-bridge/ros_metrics_bridge

ENV PYTHONPATH=/opt/ros-rtsp-bridge

# The base image keeps ENTRYPOINT ["/usr/bin/tini", "--", "/ros_entrypoint.sh"]
# and the entrypoint runs `/bin/bash -c "$@"`, so the default command must be a
# single string (a list would make bash treat only the first word as the
# command). Pods that override `args` replace this CMD entirely.
CMD ["python3 -m ros_rtsp_bridge.bridge"]
