#!/usr/bin/env bash
# build_deploy.sh — build the standalone deployment package of the original
# controller program (this repository), for the target the package supports.
#
# Usage:
#   ./build_deploy.sh --target sim --output dist/x2-tennis-controller-sim.tar.gz
#
# Options:
#   --target TARGET    sim | aarch64.  Only sim is supported today; aarch64
#                      prints an explicit error and writes nothing.
#   --output PATH      Output .tar.gz path.  Required.
#   --jobs N           Parallel build workers (default: number of CPUs).
#   --work-dir DIR     Build workspace and staging directory.  Default: a
#                      temporary directory that is removed on success.
#   --keep-work        Keep the work directory after the build.
#   --image NAME       Build image for the container path.
#                      Default: $X2_DEPLOY_IMAGE or x2-deploy-build:humble.
#   -h, --help         Show this help.
#
# Build environment selection, in order:
#   1. a native ROS 2 Humble installation on this host;
#   2. the build image, when docker is available and the image exists;
#   3. an error that names the docker build command.
#
# The image is defined in docs/build/Dockerfile.  This script never modifies
# the repository: the workspace, the staging tree and the archive are written
# outside it.
#
# The output package holds the controller binary, its ROS message typesupport
# libraries, the vendored ONNX Runtime, the hardware configs and the policy
# models.  ROS 2 Humble itself is a system package on the target machine; the
# package README lists it.
set -euo pipefail

script_path="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/$(basename "${BASH_SOURCE[0]}")"
repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ros_distro="${ROS_DISTRO:-humble}"
package_base="x2-tennis-controller"
controller_pkg_dir="$repo_dir/x2_controller/x2_rl_deploy_controller"

target=""
output=""
image="${X2_DEPLOY_IMAGE:-x2-deploy-build:humble}"
jobs="${X2_BUILD_JOBS:-$(nproc)}"
work_dir=""
keep_work=0
internal_build_env=0

usage() {
  sed -n '2,38p' "$script_path" | sed 's/^# \{0,1\}//'
  exit 0
}

die() {
  echo "build_deploy.sh: $*" >&2
  exit 1
}

usage_error() {
  echo "build_deploy.sh: $*" >&2
  echo "build_deploy.sh: run --help for usage" >&2
  exit 2
}

while [ $# -gt 0 ]; do
  case "$1" in
    --target) [ $# -ge 2 ] || usage_error "--target needs a value"; target="$2"; shift 2 ;;
    --target=*) target="${1#*=}"; shift ;;
    --output) [ $# -ge 2 ] || usage_error "--output needs a value"; output="$2"; shift 2 ;;
    --output=*) output="${1#*=}"; shift ;;
    --jobs) [ $# -ge 2 ] || usage_error "--jobs needs a value"; jobs="$2"; shift 2 ;;
    --jobs=*) jobs="${1#*=}"; shift ;;
    --work-dir) [ $# -ge 2 ] || usage_error "--work-dir needs a value"; work_dir="$2"; shift 2 ;;
    --work-dir=*) work_dir="${1#*=}"; shift ;;
    --image) [ $# -ge 2 ] || usage_error "--image needs a value"; image="$2"; shift 2 ;;
    --image=*) image="${1#*=}"; shift ;;
    --keep-work) keep_work=1; shift ;;
    --internal-build-env) internal_build_env=1; shift ;;
    -h|--help) usage ;;
    *) usage_error "unknown argument '$1'" ;;
  esac
done

[ -n "$target" ] || usage_error "--target is required"
case "$target" in
  sim) ;;
  aarch64)
    echo "build_deploy.sh: --target aarch64 is not supported yet." >&2
    echo "build_deploy.sh: this package builds only the sim target; no output was written." >&2
    exit 2
    ;;
  *) usage_error "unknown target '$target' (expected sim or aarch64)" ;;
esac
case "$jobs" in
  ''|*[!0-9]*) usage_error "--jobs must be a positive integer" ;;
esac

# The build environment re-enters this script without an output path: the host
# side owns the archive, so --output is only required outside that mode.
if [ "$internal_build_env" = 0 ]; then
  [ -n "$output" ] || usage_error "--output is required"
fi
case "$output" in
  /*) ;;
  *) output="$(pwd)/$output" ;;
esac

# ---------------------------------------------------------------------------
# Probe helpers
# ---------------------------------------------------------------------------

native_ros_ready() {
  [ -f "/opt/ros/$ros_distro/setup.bash" ] || return 1
  command -v colcon >/dev/null 2>&1 || return 1
}

docker_ready() {
  command -v docker >/dev/null 2>&1 && docker info >/dev/null 2>&1
}

image_ready() {
  docker image inspect "$1" >/dev/null 2>&1
}

# ONNX Runtime lives in the build environment; the package ships it.
find_onnxruntime() {
  local candidate
  if [ -n "${ONNXRUNTIME_ROOT:-}" ] && [ -d "$ONNXRUNTIME_ROOT" ]; then
    printf '%s\n' "$ONNXRUNTIME_ROOT"
    return 0
  fi
  for candidate in /opt/onnxruntime-linux-* /opt/onnxruntime; do
    if [ -d "$candidate" ] && [ -f "$candidate/lib/libonnxruntime.so" ]; then
      printf '%s\n' "$candidate"
      return 0
    fi
  done
  return 1
}

# ---------------------------------------------------------------------------
# Package assembly.  Runs inside the build environment, with ROS sourced.
# ---------------------------------------------------------------------------

launcher_text() {
  cat <<'LAUNCHER'
#!/usr/bin/env bash
# Run the bundled controller from this package, from any directory.
#
#   bin/run.sh --simulation config/hardware/x2_tennis.yaml
#   bin/run.sh --check-config config/hardware/x2_sim_harness.yaml
#
# ROS 2 Humble must be installed on this machine.  The script sources the ROS
# underlay (or $X2_ROS_PREFIX/setup.bash when that variable is set) and this
# package's install tree, then replaces itself with the controller.
set -eu

package_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ros_prefix="${X2_ROS_PREFIX:-/opt/ros/${ROS_DISTRO:-humble}}"

set +u
if [ -f "$ros_prefix/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$ros_prefix/setup.bash"
else
  echo "run.sh: no ROS underlay at $ros_prefix; set X2_ROS_PREFIX" >&2
  exit 1
fi
# colcon writes the build-time prefix into the generated scripts. Point them at
# the extracted location so the package can move.
export COLCON_CURRENT_PREFIX="$package_dir/install"
if [ -f "$package_dir/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$package_dir/install/setup.bash"
fi
set -u

export LD_LIBRARY_PATH="$package_dir/third_party/onnxruntime/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
cd "$package_dir"
exec "$package_dir/install/x2_rl_deploy_controller/lib/x2_rl_deploy_controller/x2_rl_deploy_controller" "$@"
LAUNCHER
}

package_readme_text() {
  local ort_version="$1" commit="$2"
  cat <<EOF
# ${package_base} (sim deployment package)

Original standalone controller program for the X2 robot. Built from
\`${commit}\`.

This package is not an Arbiter Service package. It talks to the native HAL
topics (\`/aima/hal/...\`), exactly like the development checkout.

## Run

ROS 2 Humble must be installed on this machine. The package does not ship it.

\`\`\`bash
bin/run.sh --check-config config/hardware/x2_sim_harness.yaml
bin/run.sh --simulation  config/hardware/x2_sim_harness.yaml
\`\`\`

\`bin/run.sh\` sources the ROS underlay and this package's install tree, then
replaces itself with the controller. Set \`X2_ROS_PREFIX\` when the underlay is
not under \`/opt/ros/humble\`.

The controller reads its keyboard from stdin. In a container or under a
supervisor that closes stdin, give it a pipe that stays open.

## Contents

| Path | Content |
|---|---|
| \`install/\` | controller binary, \`x2_record_run\`, ROS message typesupport for the vendored \`aimdk_msgs\` |
| \`third_party/onnxruntime/\` | ONNX Runtime ${ort_version} runtime libraries |
| \`config/hardware/\` | hardware and simulation YAML configs |
| \`config/rl_model/\` | committed policy models |
| \`bin/run.sh\` | launcher |
| \`MANIFEST.txt\` | build source, commit, target and tool versions |
| \`SHA256SUMS\` | checksums of shipped files |

## System packages

Install these with the distribution package manager:

\`\`\`
ros-humble-rclcpp
ros-humble-rosgraph-msgs
ros-humble-sensor-msgs
ros-humble-nav-msgs
ros-humble-geometry-msgs
ros-humble-std-msgs
libyaml-cpp0.7
\`\`\`

The simulator or robot provides the HAL topics. This package does not start a
simulator.

## Verify

\`\`\`bash
sha256sum -c SHA256SUMS
\`\`\`
EOF
}

write_manifest() {
  local stage="$1" ort_root="$2" ort_version="$3" commit="$4" dirty="$5" built_at="$6"
  {
    echo "name: ${package_base}"
    echo "package: $(basename "$stage")"
    echo "target: sim"
    echo "commit: ${commit}"
    echo "dirty_worktree: ${dirty}"
    echo "built_at_utc: ${built_at}"
    echo "ros_distro: ${ros_distro}"
    echo "onnxruntime_version: ${ort_version}"
    echo "onnxruntime_source: ${ort_root}"
    echo "builder: build_deploy.sh"
  } >"$stage/MANIFEST.txt"
}

check_runtime_closure() {
  local stage="$1" library_path file kind output failed=0
  library_path="$stage/third_party/onnxruntime/lib"
  while IFS= read -r dir; do
    library_path="$library_path:$dir"
  done < <(find "$stage/install" -maxdepth 2 -type d -name lib | sort)
  [ -z "${LD_LIBRARY_PATH:-}" ] || library_path="$library_path:$LD_LIBRARY_PATH"
  while IFS= read -r file; do
    [ -L "$file" ] && continue
    kind="$(file -b "$file" 2>/dev/null || true)"
    case "$kind" in
      *ELF*) ;;
      *) continue ;;
    esac
    if ! output="$(LD_LIBRARY_PATH="$library_path" ldd "$file" 2>&1)"; then
      echo "build_deploy.sh: ldd failed for ${file#"$stage"/}" >&2
      echo "$output" >&2
      failed=1
      continue
    fi
    if grep -q 'not found' <<<"$output"; then
      echo "build_deploy.sh: unresolved runtime dependency in ${file#"$stage"/}:" >&2
      grep 'not found' <<<"$output" >&2
      failed=1
    fi
  done < <(find "$stage" -type f -perm -u+x)
  return "$failed"
}

check_absolute_leaks() {
  local stage="$1" forbidden="$2" file hits failed=0
  while IFS= read -r file; do
    [ -f "$file" ] || continue
    [ -L "$file" ] && continue
    # ament records the prefix path in these generated scripts and resources.
    # They honor COLCON_CURRENT_PREFIX at source time, so the recorded path is
    # not a portability defect.  run.sh sets that variable.
    case "${file#"$stage"/}" in
      install/setup.sh|install/local_setup.sh) continue ;;
      install/*/share/*/local_setup.sh|install/*/share/*/package.sh) continue ;;
      install/*/share/ament_index/resource_index/parent_prefix_path/*) continue ;;
    esac
    case "$(file -b "$file" 2>/dev/null || true)" in
      *ELF*) continue ;;
    esac
    if hits="$(grep -IlF -- "$forbidden" "$file" 2>/dev/null || true)" && [ -n "$hits" ]; then
      echo "build_deploy.sh: ${file#"$stage"/} references the build path $forbidden" >&2
      failed=1
    fi
  done < <(find "$stage" -type f)
  return "$failed"
}

assemble_package() {
  local work="$1" ws="$2"
  local stage_root="$work/stage"
  local stage="$stage_root/${package_base}-sim"
  local commit dirty built_at ort_root ort_version

  commit="$(git -C "$repo_dir" rev-parse HEAD 2>/dev/null || echo unknown)"
  if git -C "$repo_dir" diff --quiet 2>/dev/null && \
     git -C "$repo_dir" diff --cached --quiet 2>/dev/null; then
    dirty=no
  else
    dirty=yes
  fi
  built_at="$(date -u +%Y-%m-%dT%H:%M:%SZ)"

  ort_root="$(find_onnxruntime)" || die "ONNX Runtime not found in the build environment (set ONNXRUNTIME_ROOT)"
  if [ -f "$ort_root/VERSION_NUMBER" ]; then
    ort_version="$(tr -d '\r\n' <"$ort_root/VERSION_NUMBER")"
  else
    ort_version="$(basename "$ort_root" | sed 's/^onnxruntime-linux-x64-//')"
  fi

  rm -rf "$stage"
  mkdir -p "$stage"

  cp -a "$ws/install" "$stage/install"

  mkdir -p "$stage/third_party/onnxruntime/lib"
  cp -a "$ort_root/lib/." "$stage/third_party/onnxruntime/lib/"
  for license in "$ort_root"/LICENSE "$ort_root"/LICENSE.txt "$ort_root"/ThirdPartyNotices.txt; do
    [ -f "$license" ] && cp -a "$license" "$stage/third_party/onnxruntime/"
  done

  mkdir -p "$stage/config"
  cp -a "$controller_pkg_dir/config/hardware" "$stage/config/hardware"
  cp -a "$controller_pkg_dir/config/rl_model" "$stage/config/rl_model"

  mkdir -p "$stage/bin"
  launcher_text >"$stage/bin/run.sh"
  chmod 0755 "$stage/bin/run.sh"
  package_readme_text "$ort_version" "$commit" >"$stage/README.md"
  write_manifest "$stage" "$ort_root" "$ort_version" "$commit" "$dirty" "$built_at"

  check_runtime_closure "$stage" || die "runtime closure check failed"
  check_absolute_leaks "$stage" "$repo_dir" || die "package references the source tree"
  check_absolute_leaks "$stage" "$ws" || die "package references the build workspace"

  (
    cd "$stage"
    find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum >SHA256SUMS
  )

  self_check "$stage" "$work"

  # The host owns the archive and may see the work directory under a different
  # path than the build environment (container mount).  Report it relative.
  printf 'STAGE:%s\n' "${stage#"$work"/}"
}

self_check() {
  local stage="$1" work="$2" config output
  for config in x2_sim_harness.yaml x2_tennis.yaml; do
    if ! output="$(env -i HOME="$work" PATH=/usr/local/bin:/usr/bin:/bin LANG=C.UTF-8 \
        "$stage/bin/run.sh" --check-config "config/hardware/$config" 2>&1)"; then
      echo "build_deploy.sh: staged package failed --check-config for $config:" >&2
      printf '%s\n' "$output" >&2
      die "self-check failed"
    fi
    if ! grep -qi 'pass' <<<"$output"; then
      echo "build_deploy.sh: --check-config for $config reported no PASS:" >&2
      printf '%s\n' "$output" >&2
      die "self-check failed"
    fi
  done
}

build_in_environment() {
  local work="$1"
  local ws="$work/ws"
  echo "== repository : $repo_dir"
  echo "== workspace  : $ws"
  echo "== jobs       : $jobs"
  echo "== ros        : $ros_distro"
  X2_BUILD_WS="$ws" X2_BUILD_JOBS="$jobs" bash "$repo_dir/scripts/build_local.sh"
  assemble_package "$work" "$ws"
}

# ---------------------------------------------------------------------------
# Host side
# ---------------------------------------------------------------------------

if [ "$internal_build_env" = 1 ]; then
  [ -n "$work_dir" ] || die "--internal-build-env requires --work-dir"
  work_dir="$(cd "$work_dir" && pwd)"
  build_in_environment "$work_dir"
  exit 0
fi

if [ -z "$work_dir" ]; then
  work_dir="$(mktemp -d "${TMPDIR:-/tmp}/x2-deploy-build.XXXXXX")"
  trap 'if [ "$keep_work" = 0 ]; then rm -rf "$work_dir"; fi' EXIT
else
  mkdir -p "$work_dir"
  work_dir="$(cd "$work_dir" && pwd)"
fi

cleanup_output() {
  rm -f "$output.tmp"
}
trap 'cleanup_output; if [ "$keep_work" = 0 ]; then rm -rf "$work_dir"; fi' EXIT

echo "== target     : sim"
echo "== output     : $output"
echo "== work dir   : $work_dir"

build_log="$work_dir/build.log"
stage_rel=""
if native_ros_ready; then
  echo "== environment: native ROS 2 $ros_distro"
  if ! (
    set +u
    # shellcheck disable=SC1090
    source "/opt/ros/$ros_distro/setup.bash"
    "$script_path" --internal-build-env --target sim --work-dir "$work_dir" --jobs "$jobs"
  ) >"$build_log" 2>&1; then
    cat "$build_log" >&2
    die "build failed; log: $build_log"
  fi
  stage_rel="$(sed -n 's/^STAGE://p' "$build_log" | tail -n 1)"
elif docker_ready; then
  if ! image_ready "$image"; then
    echo "build_deploy.sh: docker runs here, but the build image '$image' is missing." >&2
    echo "build_deploy.sh: build it from the Dockerfile in this repository:" >&2
    echo "" >&2
    echo "    docker build -t $image docs/build" >&2
    echo "" >&2
    echo "build_deploy.sh: then run this command again. No output was written." >&2
    exit 1
  fi
  echo "== environment: container $image"
  docker_args=(run --rm --network none)
  if [ "$(id -u)" -ne 0 ]; then
    docker_args+=(--user "$(id -u):$(id -g)")
  fi
  docker_args+=(
    -w /work
    -e HOME=/work
    -e "X2_BUILD_JOBS=$jobs"
    -v "$repo_dir:/src:ro"
    -v "$work_dir:/work"
  )
  if [ -n "${ONNXRUNTIME_ROOT:-}" ]; then
    docker_args+=(-e "ONNXRUNTIME_ROOT=$ONNXRUNTIME_ROOT")
  fi
  if ! docker "${docker_args[@]}" "$image" bash -lc \
      "source /opt/ros/$ros_distro/setup.bash && \
       exec /src/build_deploy.sh --internal-build-env --target sim \
         --work-dir /work --jobs $jobs" >"$build_log" 2>&1; then
    cat "$build_log" >&2
    die "build failed; log: $build_log"
  fi
  stage_rel="$(sed -n 's/^STAGE://p' "$build_log" | tail -n 1)"
else
  echo "build_deploy.sh: no native ROS 2 $ros_distro and no usable docker on this host." >&2
  echo "build_deploy.sh: install ROS 2 $ros_distro, or install docker and build the image:" >&2
  echo "" >&2
  echo "    docker build -t $image docs/build" >&2
  echo "" >&2
  echo "build_deploy.sh: no output was written." >&2
  exit 1
fi

[ -n "$stage_rel" ] || die "the build environment reported no staging directory"
stage="$work_dir/$stage_rel"
[ -d "$stage" ] || die "staging directory missing after the build: $stage"

mkdir -p "$(dirname "$output")"
tar -czf "$output.tmp" -C "$(dirname "$stage")" "$(basename "$stage")"
mv "$output.tmp" "$output"

size="$(du -h "$output" | cut -f1)"
sha="$(sha256sum "$output" | cut -d' ' -f1)"
echo
echo "== package    : $output"
echo "== size       : $size"
echo "== sha256     : $sha"
echo "== unpack     : tar -xzf $(basename "$output") && $(basename "$stage")/bin/run.sh --check-config config/hardware/x2_sim_harness.yaml"
if [ "$keep_work" = 1 ]; then
  echo "== work kept  : $work_dir"
fi
