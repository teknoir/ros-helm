# Nvidia Isaac ROS Helm Chart

This chart deploys the ROS to a Kubernetes cluster.

> The implementation of the Helm chart is right now the bare minimum to get it to work.
> The Helm Chart is not meant to be infinitely configurable, but to provide a quick way to deploy NVIROS to a Kubernetes cluster.

## Usage in Teknoir platform
Use the HelmChart to deploy the ROS to a Device.

```yaml
---
apiVersion: helm.cattle.io/v1
kind: HelmChart
metadata:
  name: ros
  namespace: default
spec:
  repo: https://teknoir.github.io/ros-helm
  chart: ros
  targetNamespace: default
  valuesContent: |-
    # Examples TBD
```

## Isaac Sim (nviros) instances

An instance with `nviros: true` runs an Isaac Sim container. Every instance
gets a shared hostPath workspace (`workspaceVolume`, default `true`) mounted at
`/ros_ws` in the `ros` container and in every artifact init container, so an
artifact downloaded by an init container can be run from the workspace. The
host directory is `hostWorkspacePath` (per instance, falling back to
`defaults.hostWorkspacePath`). Set `workspaceVolume: false` on an instance that
already mounts its own volume at `/ros_ws`.

Transport: nviros instances default to `FASTDDS_BUILTIN_TRANSPORTS=SHM`, plain
ROS instances to `UDPv4`. SHM only reaches processes that share the same host
IPC namespace, so an nviros pod that must exchange DDS traffic with ROS pods in
other pods (i.e. `hostNetwork: false`) needs `fastddsBuiltinTransports: UDPv4`,
in step with the plain ROS instances it talks to.

Extra environment variables can be added for all instances with
`defaults.env` (a list of Kubernetes `EnvVar` objects) and per instance with
`env`. Both are appended after the chart's own variables; do not repeat a name
the chart already sets - use the dedicated keys (`domainId`,
`fastddsBuiltinTransports`, `superClient`, ...) instead.

```yaml
instances:
  - name: isaac-sim
    nviros: true
    hostNetwork: false
    dnsPolicy: ClusterFirst
    fastddsBuiltinTransports: UDPv4
    commands:
      - /ros_ws/teknoir-artifacts/load-scene/run.sh
    artifacts:
      - name: load-scene
        image: us-docker.pkg.dev/teknoir/gcr.io/ros-artifact
        tag: latest
        commands:
          - mkdir -p /ros_ws/teknoir-artifacts/load-scene
          - cp -r ./scene/. /ros_ws/teknoir-artifacts/load-scene/
    env:
      - name: MY_VAR
        value: "my-value"
```

## Adding the repository

```bash
helm repo add teknoir-ros https://teknoir.github.io/ros-helm/
```

## Installing the chart

```bash
helm install ros teknoir-ros/ros -f values.yaml
```