# syntax=docker/dockerfile:1
FROM --platform=$BUILDPLATFORM tyoung96/kitti2bag@sha256:792dca8cb42a7349ad0ee33ddd42a4f7b8e70c0cbceaa278e011a915a9c3f477 AS kitti2bag

ARG KITTI_DATE=2011_09_26
ARG KITTI_DRIVE=0059

WORKDIR /data

RUN set -eu; \
    curl -fsSL "https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data/${KITTI_DATE}_drive_${KITTI_DRIVE}/${KITTI_DATE}_drive_${KITTI_DRIVE}_sync.zip" -o drive.zip; \
    curl -fsSL "https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data/${KITTI_DATE}_calib.zip" -o calib.zip; \
    python3 -m zipfile -e drive.zip .; \
    python3 -m zipfile -e calib.zip .; \
    rm -f drive.zip calib.zip; \
    /kitti2bag/docker_entrypoint.sh -t "${KITTI_DATE}" -r "${KITTI_DRIVE}" raw_synced .; \
    mv "kitti_${KITTI_DATE}_drive_${KITTI_DRIVE}_synced.bag" /data/kitti.bag; \
    rm -rf "${KITTI_DATE}"

FROM --platform=$BUILDPLATFORM python:3.12-slim AS kitti_bag_final

ARG KITTI_DATE=2011_09_26
ARG KITTI_DRIVE=0059

WORKDIR /data
COPY --from=kitti2bag /data/kitti.bag /data/kitti.bag

RUN set -eu; \
    pip install --no-cache-dir rosbags==0.10.10; \
    rosbags-convert --src /data/kitti.bag --dst /data/kitti \
      --exclude-topic /kitti/camera_gray_left/image_raw \
      --exclude-topic /kitti/camera_gray_left/camera_info \
      --exclude-topic /kitti/camera_gray_right/image_raw \
      --exclude-topic /kitti/camera_gray_right/camera_info; \
    python3 -c 'import os; from ruamel.yaml import YAML; y = YAML(); p = "/data/kitti/metadata.yaml"; d = y.load(open(p)); d["rosbag2_bagfile_information"]["custom_data"] = {"kitti_date": os.environ["KITTI_DATE"], "kitti_drive": os.environ["KITTI_DRIVE"]}; y.dump(d, open(p, "w"))'; \
    rm -f /data/kitti.bag

FROM alpine:3.21

RUN apk add --no-cache rsync

COPY --from=kitti_bag_final /data/kitti /bags/kitti

CMD ["sh", "-c", "mkdir -p /ros_ws/bags/kitti && rsync --checksum --itemize-changes --delete-before -avhr /bags/kitti/ /ros_ws/bags/kitti/"]
