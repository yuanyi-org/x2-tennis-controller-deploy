# aarch64 lane notes — build_arbiter_service.sh --target aarch64

Facts gathered from `cross-aarch64/{build.sh,build-image.sh,Dockerfile,versions.env,
stage.sh,package.sh,container/build-workspace.sh}` and from the Arbiter checkout's own
`Dockerfile.aarch64` / `scripts/build_aarch64.sh`. This file records what the robot
package reuses, what it deliberately does not, and which inputs are machine-local.

## What the repo's own cross flow does

1. `cross-aarch64/preflight.sh` verifies QEMU binfmt and downloads the pinned
   `onnxruntime-linux-aarch64-1.23.2.tgz` (sha256 in `cross-aarch64/versions.env`,
   `7c63c735…`) into the git-ignored `cross-aarch64/.cache/`.
2. `build-image.sh` builds `x2-cross-aarch64:latest` from `cross-aarch64/Dockerfile`
   (base `ubuntu:22.04` pinned to the arm64 digest `sha256:1cc7bb…`, TUNA mirrors,
   ROS 2 Humble arm64, ORT extracted to `/opt/onnxruntime-1.23.2`).
3. `build.sh` runs `container/build-workspace.sh` inside that image with
   `--network none`, assembling a colcon workspace from read-only mounts
   (controller + vendored aimdk_msgs + `shim/include` + ORT API-22 headers) and
   building with `--merge-install --packages-up-to x2_rl_deploy_controller`.
4. `package.sh` stages a hardware release bundle for the robot's own
   launch path (not the Arbiter package).

## The robot-fetched 1.23.0 runtime cache is NOT required for the Arbiter package

`cross-aarch64/build.sh` links the controller against
`cross-aarch64/.cache/ort-1.23.0-aarch64/libonnxruntime.so.1.23.0` when that
robot-fetched cache is present, because the robot's *system* ONNX Runtime is 1.23.0
and ORT stamps versioned symbols: a binary linked against 1.23.2 records
`VERS_1.23.2` and the robot's 1.23.0 `libonnxruntime.so.1` refuses to load it. The
repo flow equally compiles against the vendored API-22 headers
(`third_party/onnxruntime-api22`) so `OrtGetApiBase()->GetApi()` works on the
robot's older runtime.

The **Arbiter service package is different**: per the package profile it must carry
its own private runtime libraries and must not borrow the robot's system ORT. The
package therefore:

* links against the same pinned **1.23.2** aarch64 archive that
  `cross-aarch64/versions.env` freezes (compiled with the archive's own 1.23.2
  headers, i.e. the repo's `X2_ORT_API22=0` configuration), and
* ships `libonnxruntime.so.1.23.2` (+ materialized `.so.1` / `.so` and
  `libonnxruntime_providers_shared.so`) in `app/lib/`, loaded through the wrapper's
  `LD_LIBRARY_PATH` ahead of any system copy.

Link-time `VERS_1.23.2` and the bundled 1.23.2 library are self-consistent, so
`cross-aarch64/.cache/ort-1.23.0-aarch64` is **not** an input of this lane and its
absence is not a failure. If a future variant of this package must instead run
against the robot's system 1.23.0 runtime (no bundled ORT), the robot-fetched cache
and the API-22 headers become genuinely required; the build must then fail loudly
naming `cross-aarch64/.cache/ort-1.23.0-aarch64/libonnxruntime.so.1.23.0` instead
of silently linking 1.23.2.

`shim/include` is not an input either: no source of the frozen `main` commit
includes `x2_diffusion_snapshot.h` / `x2_ball_state.h`, and the current
`x2_controller/x2_rl_deploy_controller/CMakeLists.txt` has no `../../shim`
reference (the mounts in `container/build-workspace.sh` are stale for this tree).

## How the aarch64 lane picks its build container (in order)

1. `x2-cross-aarch64:latest` present → `docker run --network none` exactly like the
   repo's `build.sh` (ORT at `/opt/onnxruntime-1.23.2` inside the image).
2. `ros:humble-ros-base` usable under `--platform linux/arm64` (QEMU binfmt) →
   offline run; the image already carries `build-essential cmake colcon
   libyaml-cpp-dev libeigen3-dev ros-humble-rosidl-default-generators`, and ORT
   comes from the resolved pinned prefix mounted read-only.
3. docker + working network → temporary build context holding a copy of
   `cross-aarch64/{Dockerfile,container/}` plus the pinned archive under
   `.cache/`, then `docker build --platform linux/arm64` with the same
   `ONNXRUNTIME_SHA256` build argument, tagged `x2-cross-aarch64:latest`, then (1).
   Nothing is written into the repository working tree.
4. Otherwise the build fails with an explicit message naming QEMU binfmt
   (`cross-aarch64/enable-qemu.sh`) and the pinned archive URL.

The whole workspace is compiled under QEMU (slow, ~15 min class), `BUILD_TESTING=OFF`,
`--merge-install`, in TWO stages into one merged prefix (the pattern of the Arbiter
repo's own `Dockerfile.aarch64`): first `aimdk_msgs` + `x2_module_interfaces`
(`--packages-up-to x2_module_interfaces`, the Arbiter checkout dir as an extra base
path), then — after sourcing that prefix — `x2_rl_deploy_controller`
(`--packages-select`). The two stages exist because the controller's `package.xml`
deliberately does not depend on `x2_module_interfaces` (so native builds of this
repository alone keep working); a single `--packages-up-to x2_rl_deploy_controller`
would silently skip the message package and the
`find_package(x2_module_interfaces)` conditional that creates the
`x2_tennis_arbiter_service` target would not fire. The build script asserts all
three packages are present in the merged prefix afterwards. The ldd closure check
runs inside the same arm64 container, so only genuine arm64 ELF resolution is
accepted; every non-`/opt/ros/humble`, non-base-library dependency it discovers
(e.g. `libyaml-cpp.so.0.7`) is copied into `app/lib/`.

## Resolving the pinned aarch64 archive (machine-local reality)

`packaging/ort-pins.txt` carries the repo pin (`aarch64_archive_sha256` from
`versions.env`). Resolution order in `build_arbiter_service.sh`:

1. `$X2_ADAPTER_ASSET_CACHE/onnxruntime-linux-aarch64-1.23.2.tgz` with matching
   archive sha256;
2. download from the pinned URL (verified);
3. offline fallback: an already-extracted SDK directory. On this workstation the
   byte-verified SDK exists inside the locally built `x2-arbiter-arm:*` images at
   `/opt/onnxruntime-linux-aarch64-1.23.2`; the build extracts it with
   `docker create` + `docker cp`, re-verifies `libonnxruntime.so.1.23.2` /
   `libonnxruntime_providers_shared.so` against `packaging/ort-pins.txt`, and
   caches the SDK directory for later runs. A clean machine without the archive
   and without these images fails with the pinned URL and expected sha256 named
   in the error — no substitute library is ever used.

Note: at pin time (2026-12-06) the upstream URL was not reachable from this
workstation's egress (`microsoft/onnxruntime` resolves 404 through both the HTTP
and SOCKS proxies), so the archive-level sha256 for the x86_64 lane is recorded as
unconfirmed in `packaging/ort-pins.txt`; member-level sha256s are verified instead.
See the provenance section of that file.
