# Build environment for the deployment package

`Dockerfile` in this directory defines the image that `./build_deploy.sh`
uses when the host has no native ROS 2 Humble installation.

## When you need it

`build_deploy.sh` selects the build environment in this order:

1. a native ROS 2 Humble installation (`/opt/ros/humble/setup.bash` plus
   `colcon` on the host);
2. this build image, if `docker` runs on the host and the image exists;
3. an error.

## Build the image

```bash
docker build -t x2-deploy-build:humble docs/build
```

A filtered network can stall the ONNX Runtime download. Use a mirror:

```bash
docker build -t x2-deploy-build:humble \
  --build-arg ONNXRUNTIME_URL=https://mirror.example/onnxruntime-linux-x64-1.23.2.tgz \
  docs/build
```

## What the image contains

| Item | Version | Why |
|---|---|---|
| ROS 2 Humble base | `ros:humble-ros-base` | build against the target ROS ABI |
| `colcon`, `cmake`, `build-essential` | image packages | compile the workspace |
| `libyaml-cpp-dev`, `libeigen3-dev` | image packages | controller build dependencies |
| `ros-humble-rosidl-default-generators` | image packages | generate the vendored `aimdk_msgs` |
| ONNX Runtime | `1.23.2` | the controller links it; the package ships it |

## Use a different image

Set `X2_DEPLOY_IMAGE` or pass `--image NAME`:

```bash
X2_DEPLOY_IMAGE=x2-deploy-build:humble ./build_deploy.sh --target sim --output dist/x2-tennis-controller-sim.tar.gz
```

## Notes

- The build runs as your user id, so files in the working directory stay
  owned by you.
- The repository is mounted read-only. The build workspace and the staging
  directory live in a temporary directory outside the repository.
- ROS 2 is not part of the output package. The target machine must install
  the ROS packages listed in the repository README.
