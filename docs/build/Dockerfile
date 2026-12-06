# Build environment for ./build_deploy.sh --target sim.
#
# The image holds the ROS 2 Humble toolchain that the deployment package is
# built against and the ONNX Runtime runtime that the controller links.  The
# package itself does not ship ROS: the target machine must install the ROS
# packages listed in the repository README.
#
# Build this image on a host that has no native ROS 2 Humble installation:
#
#   docker build -t x2-deploy-build:humble docs/build
#
# The ONNX Runtime archive is fetched from GitHub.  On a filtered network,
# pass a mirror instead:
#
#   docker build -t x2-deploy-build:humble \
#     --build-arg ONNXRUNTIME_URL=https://mirror.example/onnxruntime-linux-x64-1.23.2.tgz \
#     docs/build
#
# Then build the package:
#
#   ./build_deploy.sh --target sim --output dist/x2-tennis-controller-sim.tar.gz
#
# Keep ONNXRUNTIME_VERSION in step with the version the package links.  The
# script records the version it finds in the build environment.

FROM ros:humble-ros-base

ARG DEBIAN_FRONTEND=noninteractive
ARG ONNXRUNTIME_VERSION=1.23.2
ARG ONNXRUNTIME_URL=https://github.com/microsoft/onnxruntime/releases/download/v${ONNXRUNTIME_VERSION}/onnxruntime-linux-x64-${ONNXRUNTIME_VERSION}.tgz

RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      build-essential \
      cmake \
      git \
      curl \
      ca-certificates \
      file \
      libyaml-cpp-dev \
      libeigen3-dev \
      python3-colcon-common-extensions \
      ros-humble-rosidl-default-generators \
    && rm -rf /var/lib/apt/lists/*

RUN set -eux; \
    curl -fsSL --retry 5 --retry-delay 3 --retry-all-errors \
      -o /tmp/onnxruntime.tgz "${ONNXRUNTIME_URL}"; \
    mkdir -p /opt; \
    tar -xzf /tmp/onnxruntime.tgz -C /opt; \
    mv "/opt/onnxruntime-linux-x64-${ONNXRUNTIME_VERSION}" /opt/onnxruntime; \
    rm /tmp/onnxruntime.tgz; \
    test -f /opt/onnxruntime/lib/libonnxruntime.so

ENV ONNXRUNTIME_ROOT=/opt/onnxruntime
ENV LANG=C.UTF-8

WORKDIR /work
