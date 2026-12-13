# syntax=docker/dockerfile:1
# Note: tyoung96/kitti2bag is linux/amd64 only; on an amd64 CI runner $BUILDPLATFORM runs
# conversion natively once for both target architectures (on an arm64 host it runs under emulation).
FROM --platform=$BUILDPLATFORM tyoung96/kitti2bag@sha256:792dca8cb42a7349ad0ee33ddd42a4f7b8e70c0cbceaa278e011a915a9c3f477 AS kitti2bag

ARG KITTI_DATE=2011_09_26
ARG KITTI_DRIVE=0059
ARG KITTI_DRIVE_SHA256=9fcb9d904380742d93c6d4ad96c4855b41fb7d5443a03a497c38d640d6370348
ARG KITTI_CALIB_SHA256=e0108cfd000cf802c14ed94fba38601185c792e5640abba015a34b7a85b812e0

WORKDIR /data

RUN set -eu; \
    curl -fsSL --retry 5 "https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data/${KITTI_DATE}_drive_${KITTI_DRIVE}/${KITTI_DATE}_drive_${KITTI_DRIVE}_sync.zip" -o drive.zip; \
    curl -fsSL --retry 5 "https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data/${KITTI_DATE}_calib.zip" -o calib.zip; \
    if [ -n "${KITTI_DRIVE_SHA256}" ]; then echo "${KITTI_DRIVE_SHA256}  drive.zip" | sha256sum -c -; fi; \
    if [ -n "${KITTI_CALIB_SHA256}" ]; then echo "${KITTI_CALIB_SHA256}  calib.zip" | sha256sum -c -; fi; \
    python3 -m zipfile -e drive.zip .; \
    python3 -m zipfile -e calib.zip .; \
    rm -f drive.zip calib.zip; \
    /kitti2bag/docker_entrypoint.sh -t "${KITTI_DATE}" -r "${KITTI_DRIVE}" raw_synced .; \
    mv "kitti_${KITTI_DATE}_drive_${KITTI_DRIVE}_synced.bag" /data/kitti.bag; \
    rm -rf "${KITTI_DATE}"

FROM --platform=$BUILDPLATFORM python:3.12-slim@sha256:5b5fe805d367f8f5a359ded6ab2652b7f9a206453ee6ee789c0045ba6ec15016 AS kitti_bag_final

ARG KITTI_DATE=2011_09_26
ARG KITTI_DRIVE=0059

WORKDIR /data

RUN --mount=type=bind,from=kitti2bag,source=/data/kitti.bag,target=/in/kitti.bag \
    set -eu; \
    pip install --no-cache-dir rosbags==0.10.10 ruamel.yaml==0.19.1; \
    rosbags-convert --src /in/kitti.bag --dst /data/kitti \
      --exclude-topic /kitti/camera_gray_left/image_raw \
      --exclude-topic /kitti/camera_gray_left/camera_info \
      --exclude-topic /kitti/camera_gray_right/image_raw \
      --exclude-topic /kitti/camera_gray_right/camera_info; \
    python3 -c 'import os; from ruamel.yaml import YAML; y = YAML(); p = "/data/kitti/metadata.yaml"; d = y.load(open(p)); d["rosbag2_bagfile_information"]["custom_data"] = {"kitti_date": os.environ["KITTI_DATE"], "kitti_drive": os.environ["KITTI_DRIVE"]}; y.dump(d, open(p, "w"))'

FROM alpine:3.21@sha256:bc21487101ae47172509130ee1092cc273a831968d64b617776d1f69c81e42ab

# hadolint ignore=DL3018
RUN apk add --no-cache rsync

COPY --link --from=kitti_bag_final /data/kitti /bags/kitti

CMD ["sh", "-c", "mkdir -p /ros_ws/bags/kitti && rsync --checksum --itemize-changes --delete-before -avhr /bags/kitti/ /ros_ws/bags/kitti/"]
