# x2-tennis-controller-deploy

Standalone source repository for the X2 policy controller. It is the C++ / ROS 2
runtime that reads robot feedback, runs the ONNX policies, and produces per-joint PD
commands for the AgiBot X2.

This repository was split out of `x2_docker` so the controller can be built, tested and
packaged on its own, and later integrated into `x2-arbiter` as an external service.

## Provenance

| Field | Value |
|---|---|
| Source repository | `~/projects/x2_docker` |
| Source commit | `8fff7dc` (2026-11-25, "manual commit, tools, docs and commits") |
| Copy date | 2026-12-04 (+08) |
| Copy method | `git ls-files` list of the controller package, ARM64 build tree, docs and design documents; working tree content |

The source repository has no uncommitted changes in the copied paths. The copy is a
byte-for-byte copy of the tracked files. No code was modified during the split.

## Layout

```
aimdk_msgs/                              vendored interface subset (13 files, see SOURCE.md)
x2_controller/x2_rl_deploy_controller/   ROS 2 package (the controller)
  src/                                   91 source files
  include/x2_rl_deploy_controller/       89 headers
  tests/                                 63 tests and gate scripts (+3 fixtures)
  tools/                                 kinematics table generators, D5 fixtures
  config/hardware/                       18 launch configurations (YAML)
  config/rl_model/                       2 committed ONNX files (see below)
  cmake/Findonnxruntime.cmake            ONNX Runtime discovery
  CMakeLists.txt, package.xml
shim/include/                            headers the controller compiles against
third_party/onnxruntime-api22/           vendored ORT API v22 headers (robot runtime 1.23.0)
cross-aarch64/                           ARM64 cross build and release packaging
scripts/build_local.sh                   one-command build inside a ROS 2 environment
build_controller.sh, deploy_controller.sh  build/deploy shortcuts
docs/                                    design, plan, operator and report documents
HARDWARE_CONTROLLER_DESIGN.md            agreed hardware-controller design
REAL_ROBOT_DEPLOYMENT.md                 robot audit and commissioning record
SIM_TORSO_IMU.md                         IMU source provenance for sim and hardware
```

The relative paths are deliberate. `CMakeLists.txt` resolves the shim as
`${CMAKE_CURRENT_SOURCE_DIR}/../../shim/include`, and `cross-aarch64/` resolves the
repository root from its own location. Keep the two-level layout
`x2_controller/<package>` unless those paths are changed at the same time.

## What is not here

These items stayed in `x2_docker` and are not needed to build or run the controller:

| Item | Reason |
|---|---|
| `sim_model/`, `sim.sh`, `start_harness.sh`, `release_harness.sh`, `start_controller.sh` | MuJoCo simulation harness and its launch path |
| `tools/` (Viser replay viewer, tennis shadow publisher) | offline visualisation tools |
| `analysis/` | native capture probes, replay and estimator studies |
| `orchestration/` | local work logs; git-ignored in the source repository |
| `x2_controller/build`, `install`, `log`, `logs` | build products and run logs |
| `dist-aarch64/`, `.cross-aarch64/`, `cross-aarch64/.cache/` | release and cross-build products |
| `config/rl_model/` models other than the two committed ones | artifacts, 2.3 GB in the source checkout |
| `shim/bandhook.c`, `shim/include/mujoco/` | simulator-side hook and MuJoCo headers |

The simulation harness is a consumer of the controller, not part of it. The arbiter
simulation supplies the HAL topics later.

## Build

Only a ROS 2 Humble environment and an ONNX Runtime install are required. The
vendor `aimdk_msgs` package is vendored here, so the two-tree union step that
`x2_docker` documents is not needed.

### x86-64 development build

```bash
docker run --rm -it \
  -v "$PWD:/work/x2-tennis-controller-deploy:ro" -v "$PWD/.build-ws:/ws" -w /ws \
  -e HOME=/ws -e ONNXRUNTIME_ROOT=/opt/onnxruntime-linux-x64-1.23.2 \
  -e X2_BUILD_WS=/ws/ws \
  x2-humble:latest bash -lc \
  'source /opt/ros/humble/setup.bash && bash /work/x2-tennis-controller-deploy/scripts/build_local.sh'
```

Add `--test` to `build_local.sh` to build and run the 34 ctests.

In an already-sourced ROS shell on the host, the same command is:

```bash
source /opt/ros/humble/setup.bash
export ONNXRUNTIME_ROOT=/path/to/onnxruntime
./scripts/build_local.sh            # add --test for ctest
```

### Deployment package

`build_deploy.sh` builds the standalone deployment package: the controller, its
message typesupport, ONNX Runtime and the configs, ready to unpack and run from
any directory. It is not an Arbiter Service package, and it keeps the native
HAL topics.

```bash
./build_deploy.sh --target sim --output dist/x2-tennis-controller-sim.tar.gz
```

The script picks the build environment in this order: a native ROS 2 Humble
installation on the host, the build image, then an error that names the docker
build command. The image is defined in
[`docs/build/Dockerfile`](docs/build/Dockerfile):

```bash
docker build -t x2-deploy-build:humble docs/build
```

`--target aarch64` reports that the target is not supported and writes nothing.
Use `build_controller.sh robot` with `cross-aarch64/` for the robot lane.

The package holds `install/`, `third_party/onnxruntime/`, `config/hardware/`,
`config/rl_model/`, `bin/run.sh`, `MANIFEST.txt` and `SHA256SUMS`. Before it
writes the archive, the script checks the runtime closure, rejects build paths
inside the packaged files, and runs `--check-config` on the simulation configs
from the staged tree.

ROS 2 Humble is a system package on the target machine; the package does not
ship it:

```
ros-humble-rclcpp ros-humble-rosgraph-msgs ros-humble-sensor-msgs
ros-humble-nav-msgs ros-humble-geometry-msgs ros-humble-std-msgs libyaml-cpp0.7
```

The workspace is `.build-ws/` by default and is git-ignored. Override with
`X2_BUILD_WS`.

ONNX Runtime is located by `x2_controller/x2_rl_deploy_controller/cmake/Findonnxruntime.cmake`,
which searches `onnxruntime_DIR`, `ONNXRUNTIME_ROOT`, `ONNXRUNTIME_DIR`, then
`/opt/onnxruntime-*`, `/usr/local`, `/usr`. It does not trust a CMake package
config, because an imported target that points at a missing path is a common
failure in prepared images.

### ARM64 robot release

```bash
./build_controller.sh robot --release-id my-release
./deploy_controller.sh --release x2-policy-my-release
```

`cross-aarch64/README.md` documents the full cross-build, verification and
packaging pipeline. The target robot does not compile; the release is built on
this workstation. All paths in `cross-aarch64/versions.env` are repository
relative and can be overridden (`X2_AIMDK_MSGS_DIR`, `X2_CONTROLLER_SRC_DIR`,
`X2_STANDING_POLICY_ONNX`, ...).

### Continuing this work

`docs/HANDOVER-2026-12-04.md` states what remains — the arbiter service entry — and the
verified way to run each policy in the MuJoCo simulator.

### Test status

`./scripts/build_local.sh --test` builds every test target and runs `ctest`:
**27 of 34 tests pass**. The removed VAE, diffusion and flow-matching lanes took
their thirteen test targets with them. No remaining failure comes from the
removal.

| Test | Cause |
|---|---|
| `runtime_wiring_tests` | Source/test drift: the standing engage path calls `RequestManagerOwnership(policy_family_owner::kStandingPolicy, ...)`, the test expects `identity.manager_runner_id`. |
| `loader_contract_tests` | Needs the committed policy models in `config/rl_model/`; it loads `x2_sim_harness.yaml` and resolves the standing and tracking specs it names. |
| `flake8`, `pep257` | Pre-existing style failures in files this repository does not change. |
| `lint_cmake` | Two indentation errors in `CMakeLists.txt` (lines 174 and 175) that predate the policy-lane removal. |
| `uncrustify` | The image's `ament_uncrustify` configuration sets `sp_cpp_lambda_paren`, which the installed `uncrustify` no longer accepts, so the tool exits non-zero on every file. |

`xmllint` needs network access to fetch `package_format3.xsd`. It passes in a
container with network and fails under `--network none`.

## Known follow-ups after the split

1. Five models are committed: `x2_qianghuo_dr.onnx` (tracking),
   `x2_velocity_standing.onnx` (standing), `x2_velocity_recovery-n25.onnx` (harness and
   hardware release), `x2_velocity_tennis.onnx` (tennis) and
   `x2_velocity_standing_carry_vel.onnx` (the tennis carry pose).  Every shipped
   configuration loads from this directory.  `cross-aarch64/versions.env` still allows
   `X2_STANDING_POLICY_ONNX` to override the hardware release model.
2. `tests/loader_json_contract.sh` and several `tools/` scripts contain absolute paths
   to this workstation (`~/projects/mjlab`, `~/projects/deploy/third_party`). They are
   development gates, not build dependencies.
3. The controller still publishes `/aima/hal/...` directly. The arbiter integration adds a
   second entry point; it does not change this one.

## Controller facts

- Joint model: 31 named joints in four groups, dispatched as `arm`, `head`, `leg`, `waist`
  (14 / 2 / 12 / 3).
- Publish rate: 500 Hz. Policy rate: 50 Hz.
- Command fields: position, stiffness, damping. Velocity and feed-forward effort are 0.
- Policy targets are not clipped by joint limits; the design is recorded in
  `HARDWARE_CONTROLLER_DESIGN.md` section 5.1.
- Modes: `OBSERVE_ONLY`, `DAMPING`, `JOINT_DEFAULT_TRANSITION`, `JOINT_DEFAULT_HOLD`,
  `RL_BLEND`, `RL_ACTIVE`, `LATCHED_DAMPING`.
- The controller does not migrate the AimDK system state. It only reads
  `GetSystemState` as evidence.

## Arbiter service adapter

This repository also builds the `x2_tennis_controller_deploy` Arbiter managed-Service
package (candidate-only entry; it never publishes HAL commands itself). See
[docs/arbiter-adapter.html](docs/arbiter-adapter.html) for the adapter notes — the
build copies that file into each package as `README.html`:

```
./build_arbiter_service.sh --target sim      --output dist/arbiter/sim/<arch>/x2_tennis_controller_deploy-arbiter-sim-<arch>.tar.gz
./build_arbiter_service.sh --target aarch64 --output dist/arbiter/aarch64/x2_tennis_controller_deploy-arbiter-aarch64.tar.gz
```
