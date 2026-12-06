#!/usr/bin/env bash
# build_arbiter_service.sh — build the x2_tennis_controller_deploy Arbiter
# managed-Service package for one target.
#
# Usage:
#   ./build_arbiter_service.sh --target sim|aarch64 --output FILE.tar.gz
#
#   --output is optional; when omitted the official location from
#   docs/agent-service-integration/spec.html section 4 is used:
#     sim      dist/arbiter/sim/<arch>/<service_id>-arbiter-sim-<arch>.tar.gz
#     aarch64  dist/arbiter/aarch64/<service_id>-arbiter-aarch64.tar.gz
#
# What this script does:
#   1. resolve the pinned ONNX Runtime archive (packaging/ort-pins.txt; cache dir
#      $X2_ADAPTER_ASSET_CACHE, download from the pinned URL, or byte-verified
#      offline copies — never an unverified library);
#   2. choose a build environment: docker image x2-arbiter-sim:local (offline),
#      docker ros:humble-ros-base with apt-installed build tools (network; sim
#      only), the QEMU arm64 lanes documented in packaging/AARCH64-NOTES.md
#      (aarch64), or a direct colcon build when docker is unavailable and a ROS 2
#      Humble environment is already sourced (the no-network test container);
#   3. build the colcon workspace (vendored aimdk_msgs + x2_module_interfaces from
#      the read-only Arbiter checkout + x2_controller/x2_rl_deploy_controller);
#   4. stage x2_tennis_controller_deploy/ (manifest, preflight, README.html,
#      bin/run-arbiter-service.sh, app/{bin,config,lib,ros}) with every link
#      materialized, the runtime library closure bundled, and the staged tree
#      verified by packaging/inspect-package.py (layout, exec bits, ELF
#      e_machine, no symlinks/empty dirs, no absolute-path leaks, manifest
#      fields);
#   5. create a sanitized tar.gz (--sort=name --owner=0 --group=0
#      --numeric-owner) as a hidden temp file next to the output and atomically
#      mv it over the output.
#
# On failure the script exits nonzero, removes its temporaries, and leaves any
# previously existing package at --output untouched; that old file is NOT the
# result of the failed run.
#
# Repository hygiene: apart from the final --output artifact (dist/... by
# default) nothing inside the working tree is written; staging and build
# workspaces live under ${TMPDIR:-/tmp}. dist/ is not yet in .gitignore, so the
# staging tree deliberately stays out of the repo and only the finished tar is
# placed at the official path.
#
# Integration-test hook: X2_ARBITER_SERVICE_INSTALL_PREFIX=<dir> skips the
# colcon build and stages from that install prefix instead (used to exercise
# packaging before the x2_tennis_arbiter_service CMake target exists).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$SCRIPT_DIR"

SERVICE_ID="x2_tennis_controller_deploy"
CONTROLLER_DIR="$REPO/x2_controller/x2_rl_deploy_controller"
AIMDK_DIR="$REPO/aimdk_msgs"
PACKAGING_DIR="$REPO/packaging"
CROSS_DIR="$REPO/cross-aarch64"
PINS_FILE="$PACKAGING_DIR/ort-pins.txt"
X64_ORT_URL_PINNED="https://github.com/microsoft/onnxruntime/releases/download/v1.23.2/onnxruntime-linux-x64-1.23.2.tgz"

# The Arbiter checkout provides x2_module_interfaces (read-only base path) and,
# offline, the verified extracted x86_64 ONNX Runtime 1.23.2 tree.
X2_MODULE_INTERFACES_DEFAULT_HOST="/home/percy/works/robot/x2-arbiter/x2_module_interfaces"

SIM_IMAGE="x2-arbiter-sim:local"
ROS_BASE_IMAGE="ros:humble-ros-base"
CROSS_IMAGE="x2-cross-aarch64:latest"

usage() {
  sed -n '4,9p' "$0" | sed -e 's/^# \{0,1\}//' -e 's/^#//'
}

die() {
  echo "build_arbiter_service: error: $*" >&2
  echo "build_arbiter_service: no new package was produced; any file already present at the --output path belongs to a PREVIOUS build and must not be reported as this run's result." >&2
  exit 1
}

note() { echo "[arbiter-build] $*"; }

sha256_of() { sha256sum -b "$1" | awk '{print $1}'; }

pin_value() {
  [ -f "$PINS_FILE" ] || die "missing pin file $PINS_FILE"
  awk -F= -v key="$1" '$0 !~ /^#/ && $1 == key {sub(/^[^=]*=/, ""); print; exit}' "$PINS_FILE"
}

# --------------------------------------------------------------------------- CLI

TARGET=""
OUTPUT=""

while [ $# -gt 0 ]; do
  case "$1" in
    --target)
      [ $# -ge 2 ] || { echo "--target needs a value" >&2; usage >&2; exit 2; }
      TARGET="$2"; shift 2 ;;
    --output)
      [ $# -ge 2 ] || { echo "--output needs a value" >&2; usage >&2; exit 2; }
      OUTPUT="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *)
      echo "unknown argument '$1'" >&2; usage >&2; exit 2 ;;
  esac
done

case "$TARGET" in
  sim|aarch64) ;;
  "")
    echo "missing --target (sim or aarch64)" >&2; usage >&2; exit 2 ;;
  *)
    echo "invalid --target '$TARGET' (expected sim or aarch64)" >&2; usage >&2; exit 2 ;;
esac

BUILD_ARCH="$(uname -m)"
case "$BUILD_ARCH" in
  x86_64|aarch64) ;;
  *) die "unsupported build machine architecture '$BUILD_ARCH'" ;;
esac

if [ -z "$OUTPUT" ]; then
  if [ "$TARGET" = "sim" ]; then
    OUTPUT="$REPO/dist/arbiter/sim/$BUILD_ARCH/$SERVICE_ID-arbiter-sim-$BUILD_ARCH.tar.gz"
  else
    OUTPUT="$REPO/dist/arbiter/aarch64/$SERVICE_ID-arbiter-aarch64.tar.gz"
  fi
  note "--output omitted; using the official default path $OUTPUT"
fi
case "$OUTPUT" in
  /*) ;;
  *) OUTPUT="$(pwd)/$OUTPUT" ;;
esac

# ------------------------------------------------------------------ pinned assets

X64_URL="$(pin_value x64_url)"
X64_ARCHIVE_SHA="$(pin_value x64_archive_sha256)"
X64_LIB_SHA="$(pin_value x64_lib_sha256)"
X64_PROVIDERS_SHA="$(pin_value x64_providers_sha256)"
ARM_URL="$(pin_value aarch64_url)"
ARM_ARCHIVE_SHA="$(pin_value aarch64_archive_sha256)"
ARM_LIB_SHA="$(pin_value aarch64_lib_sha256)"
ARM_PROVIDERS_SHA="$(pin_value aarch64_providers_sha256)"

[ -n "$X64_URL" ] && [ -n "$X64_LIB_SHA" ] && [ -n "$X64_PROVIDERS_SHA" ] \
  || die "packaging/ort-pins.txt is missing required x64 pins"
[ -n "$ARM_URL" ] && [ -n "$ARM_ARCHIVE_SHA" ] && [ -n "$ARM_LIB_SHA" ] && [ -n "$ARM_PROVIDERS_SHA" ] \
  || die "packaging/ort-pins.txt is missing required aarch64 pins"
[ "$X64_URL" = "$X64_ORT_URL_PINNED" ] \
  || die "packaging/ort-pins.txt x64_url ($X64_URL) no longer matches the pinned release URL $X64_ORT_URL_PINNED"

if [ -f "$CROSS_DIR/versions.env" ]; then
  repo_arm_sha="$(awk -F= '$1 == "ONNXRUNTIME_SHA256" {sub(/^[^=]*=/, ""); print; exit}' "$CROSS_DIR/versions.env")"
  if [ -n "$repo_arm_sha" ] && [ "$repo_arm_sha" != "$ARM_ARCHIVE_SHA" ]; then
    die "aarch64 archive pin drift: packaging/ort-pins.txt says $ARM_ARCHIVE_SHA but cross-aarch64/versions.env says $repo_arm_sha"
  fi
fi

CACHE="${X2_ADAPTER_ASSET_CACHE:-$HOME/.cache/x2-arbiter-service-assets}"
cache_writable() {
  [ -w "$CACHE" ] && return 0
  mkdir -p "$CACHE" 2>/dev/null && [ -w "$CACHE" ]
}

# ------------------------------------------------- module interfaces (Arbiter repo)

X2_MODULE_INTERFACES_DIR_RESOLVED=""
resolve_module_interfaces_dir() {
  local candidate
  for candidate in "${X2_MODULE_INTERFACES_DIR:-}" "/workspace/x2_module_interfaces" "$X2_MODULE_INTERFACES_DEFAULT_HOST"; do
    [ -n "$candidate" ] || continue
    if [ -f "$candidate/package.xml" ] && [ -f "$candidate/msg/ControlCommand.msg" ]; then
      X2_MODULE_INTERFACES_DIR_RESOLVED="$candidate"
      return 0
    fi
  done
  return 1
}

# ------------------------------------------------------------------- temp cleanup

HOST_TMP="$(mktemp -d "${TMPDIR:-/tmp}/x2tennis-outer-XXXXXX")"
INNER_WS=""; INNER_STAGE=""; INNER_TMP_TAR=""
cleanup_all() {
  [ -n "$HOST_TMP" ] && rm -rf -- "$HOST_TMP"
  [ -n "$INNER_WS" ] && rm -rf -- "$INNER_WS"
  [ -n "$INNER_STAGE" ] && rm -rf -- "$INNER_STAGE"
  [ -n "$INNER_TMP_TAR" ] && rm -f -- "$INNER_TMP_TAR"
  return 0
}
trap cleanup_all EXIT

# ------------------------------------------------------------------ ONNX Runtime

# verify_ort_prefix <prefix> <lib_sha> <providers_sha>: member-level pin check.
verify_ort_prefix() {
  local prefix="$1" lib_sha="$2" providers_sha="$3" got
  [ -f "$prefix/include/onnxruntime_cxx_api.h" ] || return 1
  [ -f "$prefix/lib/libonnxruntime.so.1.23.2" ] || return 1
  [ -f "$prefix/lib/libonnxruntime_providers_shared.so" ] || return 1
  got="$(sha256_of "$prefix/lib/libonnxruntime.so.1.23.2")"
  [ "$got" = "$lib_sha" ] || return 1
  got="$(sha256_of "$prefix/lib/libonnxruntime_providers_shared.so")"
  [ "$got" = "$providers_sha" ] || return 1
  return 0
}

# extract_archive_verified <tgz> <versioned-dir> <lib_sha> <providers_sha> <archive_sha>
# Sets ORT_PREFIX on success. Returns 2 on archive-sha mismatch, 3 on member failure.
extract_archive_verified() {
  local archive="$1" versioned="$2" lib_sha="$3" providers_sha="$4" archive_sha="$5" got prefix
  if [ -n "$archive_sha" ]; then
    got="$(sha256_of "$archive")"
    [ "$got" = "$archive_sha" ] || return 2
  fi
  rm -rf "$HOST_TMP/ort-extract"
  mkdir -p "$HOST_TMP/ort-extract"
  tar -xzf "$archive" -C "$HOST_TMP/ort-extract"
  prefix="$HOST_TMP/ort-extract/$versioned"
  verify_ort_prefix "$prefix" "$lib_sha" "$providers_sha" || return 3
  if [ -z "$archive_sha" ]; then
    note "WARNING: the archive-level sha256 of $(basename "$archive") is unconfirmed in packaging/ort-pins.txt; member bytes were verified instead ($lib_sha)."
  fi
  ORT_PREFIX="$prefix"
  return 0
}

try_download() {
  local url="$1" dest="$2"
  curl -fL --retry 4 --retry-delay 3 --connect-timeout 15 --max-time 900 \
       -o "$dest.part" "$url" >/dev/null 2>&1 || { rm -f "$dest.part"; return 1; }
  mv -f "$dest.part" "$dest"
}

# obtain_ort_prefix: sets ORT_PREFIX to a host path carrying include/ + lib/.
obtain_ort_prefix() {
  local archive versioned url archive_sha lib_sha providers_sha cached rc candidate
  if [ "$TARGET" = "sim" ]; then
    archive="onnxruntime-linux-x64-1.23.2.tgz"
    versioned="onnxruntime-linux-x64-1.23.2"
    url="$X64_URL"; archive_sha="$X64_ARCHIVE_SHA"
    lib_sha="$X64_LIB_SHA"; providers_sha="$X64_PROVIDERS_SHA"
  else
    archive="onnxruntime-linux-aarch64-1.23.2.tgz"
    versioned="onnxruntime-linux-aarch64-1.23.2"
    url="$ARM_URL"; archive_sha="$ARM_ARCHIVE_SHA"
    lib_sha="$ARM_LIB_SHA"; providers_sha="$ARM_PROVIDERS_SHA"
  fi
  cached="$CACHE/$archive"

  # (1) cached archive
  if [ -f "$cached" ]; then
    rc=0; extract_archive_verified "$cached" "$versioned" "$lib_sha" "$providers_sha" "$archive_sha" || rc=$?
    if [ "$rc" = 0 ]; then
      note "ONNX Runtime: cached archive $cached (verified)"
      return 0
    fi
    [ "$rc" = 2 ] && die "cached $cached fails the pinned archive sha256 $archive_sha; delete it and rerun"
    note "ONNX Runtime: cached archive $cached failed member verification; trying a fresh download"
  fi

  # (2) download from the pinned URL
  if cache_writable; then
    if try_download "$url" "$cached"; then
      rc=0; extract_archive_verified "$cached" "$versioned" "$lib_sha" "$providers_sha" "$archive_sha" || rc=$?
      [ "$rc" = 0 ] || die "downloaded $cached does not match the pins in packaging/ort-pins.txt (rc=$rc)"
      note "ONNX Runtime: downloaded and verified $url"
      return 0
    fi
    note "ONNX Runtime: download from $url failed (offline or blocked egress); trying offline fallbacks"
  else
    note "ONNX Runtime: asset cache $CACHE is not writable; trying offline fallbacks"
  fi

  # (3) offline fallbacks
  if [ "$TARGET" = "sim" ]; then
    for candidate in "/workspace/thirdparty/onnxruntime-linux-x64-1.23.2" \
                     "${X2_MODULE_INTERFACES_DIR_RESOLVED%/*}/thirdparty/onnxruntime-linux-x64-1.23.2"; do
      if [ -n "${candidate%/thirdparty/*}" ] && [ -d "$candidate" ] \
         && verify_ort_prefix "$candidate" "$lib_sha" "$providers_sha"; then
        if cache_writable; then
          cp -f "$candidate/lib/libonnxruntime.so.1.23.2" "$CACHE/offline-$archive.libonnxruntime.so.1.23.2"
          cp -f "$candidate/lib/libonnxruntime_providers_shared.so" "$CACHE/offline-$archive.libonnxruntime_providers_shared.so"
          printf 'offline fallback verified %s at %s (member sha256 pins from packaging/ort-pins.txt)\n' \
            "$candidate" "$(date -u +%Y-%m-%dT%H:%M:%SZ)" > "$CACHE/offline-$archive.note"
        fi
        note "ONNX Runtime: offline fallback $candidate (member bytes verified against packaging/ort-pins.txt)"
        ORT_PREFIX="$candidate"
        return 0
      fi
    done
  else
    candidate="$CACHE/onnxruntime-linux-aarch64-1.23.2.sdk"
    if [ -d "$candidate" ] && verify_ort_prefix "$candidate" "$lib_sha" "$providers_sha"; then
      note "ONNX Runtime: cached verified aarch64 SDK directory $candidate"
      ORT_PREFIX="$candidate"
      return 0
    fi
    if command -v docker >/dev/null 2>&1 && docker info >/dev/null 2>&1; then
      local img cid
      while IFS= read -r img; do
        [ -n "$img" ] || continue
        docker run --rm --platform linux/arm64 --network none "$img" \
          test -f /opt/onnxruntime-linux-aarch64-1.23.2/lib/libonnxruntime.so.1.23.2 >/dev/null 2>&1 || continue
        cid="$(docker create --platform linux/arm64 "$img" true 2>/dev/null)" || continue
        rm -rf "$HOST_TMP/ort-sdk"; mkdir -p "$HOST_TMP/ort-sdk"
        if docker cp "$cid:/opt/onnxruntime-linux-aarch64-1.23.2" "$HOST_TMP/ort-sdk/" >/dev/null 2>&1 \
           && verify_ort_prefix "$HOST_TMP/ort-sdk/onnxruntime-linux-aarch64-1.23.2" "$lib_sha" "$providers_sha"; then
          docker rm "$cid" >/dev/null 2>&1 || true
          if cache_writable; then
            rm -rf "$CACHE/onnxruntime-linux-aarch64-1.23.2.sdk"
            cp -R "$HOST_TMP/ort-sdk/onnxruntime-linux-aarch64-1.23.2" "$CACHE/onnxruntime-linux-aarch64-1.23.2.sdk"
            printf 'SDK extracted from docker image %s at %s (member sha256 pins verified)\n' \
              "$img" "$(date -u +%Y-%m-%dT%H:%M:%SZ)" > "$CACHE/onnxruntime-linux-aarch64-1.23.2.sdk.note"
          fi
          ORT_PREFIX="$HOST_TMP/ort-sdk/onnxruntime-linux-aarch64-1.23.2"
          note "ONNX Runtime: aarch64 SDK extracted from docker image $img (member bytes verified)"
          return 0
        fi
        docker rm "$cid" >/dev/null 2>&1 || true
      done <<EOF
$(docker images --format '{{.Repository}}:{{.Tag}}' | grep -E '^x2-arbiter-arm:' | sort -r || true)
EOF
    fi
  fi

  die "cannot obtain $archive: download from $url failed and no byte-verified offline copy was found.
       Expected archive sha256: ${archive_sha:-<unconfirmed; see packaging/ort-pins.txt>}.
       Offline sources checked: /workspace/thirdparty and the Arbiter checkout thirdparty/ (x86_64); the asset-cache SDK dir and x2-arbiter-arm:* docker images (aarch64).
       Fetch the archive into $cached (or point X2_ADAPTER_ASSET_CACHE at a populated cache) and rerun."
}

# ------------------------------------------------------------------ docker helpers

docker_usable() { command -v docker >/dev/null 2>&1 && docker info >/dev/null 2>&1; }
image_exists() { docker image inspect "$1" >/dev/null 2>&1; }
image_arch() {
  local raw
  raw="$(docker image inspect --format '{{.Architecture}}' "$1" 2>/dev/null)" || return 1
  case "$raw" in
    amd64) echo "x86_64" ;;
    arm64) echo "aarch64" ;;
    *) echo "$raw" ;;
  esac
}
arm64_smoke() {
  [ "$(docker run --rm --platform linux/arm64 --network none "$1" uname -m 2>/dev/null | tail -1)" = "aarch64" ]
}
network_alive() {
  curl -fsSI --connect-timeout 8 --max-time 15 https://github.com >/dev/null 2>&1 && return 0
  curl -fsSI --connect-timeout 8 --max-time 15 http://archive.ubuntu.com/ubuntu/ >/dev/null 2>&1
}

common_docker_args() {
  local out_dir
  out_dir="$(dirname "$OUTPUT")"
  mkdir -p "$out_dir"
  printf '%s\n' \
    --rm --network none \
    --user "$(id -u):$(id -g)" \
    --tmpfs /tmp:rw,exec,size=8g \
    --volume "$REPO":/arbiter-src:ro \
    --volume "$X2_MODULE_INTERFACES_DIR_RESOLVED":/arbiter-iface:ro \
    --volume "$ORT_PREFIX":/arbiter-ort:ro \
    --volume "$out_dir":/arbiter-out \
    --env HOME=/tmp \
    --env X2_ARBITER_SERVICE_INNER=1 \
    --env X2_MODULE_INTERFACES_DIR=/arbiter-iface \
    --env X2_ORT_PREFIX=/arbiter-ort
}

inner_cmd() {
  printf '%s\n' bash /arbiter-src/build_arbiter_service.sh --target "$TARGET" \
    --output "/arbiter-out/$(basename "$OUTPUT")"
}

extra_env_args() {
  [ -n "${X2_BUILD_JOBS:-}" ] && printf '%s\n' --env "X2_BUILD_JOBS=$X2_BUILD_JOBS"
  if [ -n "${X2_ARBITER_SERVICE_INSTALL_PREFIX:-}" ]; then
    # Test hook: the pre-built install prefix is mounted by run_inner_in_container.
    printf '%s\n' --env "X2_ARBITER_SERVICE_INSTALL_PREFIX=/arbiter-install-prefix"
  fi
  return 0
}

# test_hook_mounts: emits a docker --volume line for the mock install prefix.
test_hook_mounts() {
  [ -n "${X2_ARBITER_SERVICE_INSTALL_PREFIX:-}" ] || return 0
  printf '%s\n' --volume "$X2_ARBITER_SERVICE_INSTALL_PREFIX":/arbiter-install-prefix:ro
}

# run_inner_in_container <image> [docker args...]
run_inner_in_container() {
  local image="$1"; shift
  note "building inside container $image"
  local -a run=(docker run)
  local arg
  while IFS= read -r arg; do [ -n "$arg" ] && run+=("$arg"); done \
    < <(common_docker_args; extra_env_args; test_hook_mounts; printf '%s\n' "$@"; printf '%s\n' "$image"; inner_cmd)
  "${run[@]}"
}

# run_sim_apt_lane: ros:humble-ros-base + apt build tools (needs network), root.
run_sim_apt_lane() {
  local out_dir out_base arg
  out_dir="$(dirname "$OUTPUT")"; out_base="$(basename "$OUTPUT")"
  mkdir -p "$out_dir"
  local -a run=(docker run --rm
    --volume "$REPO":/arbiter-src:ro
    --volume "$X2_MODULE_INTERFACES_DIR_RESOLVED":/arbiter-iface:ro
    --volume "$ORT_PREFIX":/arbiter-ort:ro
    --volume "$out_dir":/arbiter-out
    --env HOME=/tmp --tmpfs /tmp:rw,exec,size=8g
    --env X2_ARBITER_SERVICE_INNER=1
    --env X2_MODULE_INTERFACES_DIR=/arbiter-iface
    --env X2_ORT_PREFIX=/arbiter-ort)
  [ -n "${X2_BUILD_JOBS:-}" ] && run+=(--env "X2_BUILD_JOBS=$X2_BUILD_JOBS")
  if [ -n "${X2_ARBITER_SERVICE_INSTALL_PREFIX:-}" ]; then
    run+=(--volume "$X2_ARBITER_SERVICE_INSTALL_PREFIX":/arbiter-install-prefix:ro
          --env X2_ARBITER_SERVICE_INSTALL_PREFIX=/arbiter-install-prefix)
  fi
  local key
  for key in http_proxy https_proxy no_proxy HTTP_PROXY HTTPS_PROXY NO_PROXY; do
    [ -n "${!key:-}" ] && run+=(--env "$key=${!key}")
  done
  run+=("$ROS_BASE_IMAGE" bash -c "
    set -euo pipefail
    export DEBIAN_FRONTEND=noninteractive
    apt-get update
    apt-get install -y --no-install-recommends build-essential cmake python3-colcon-common-extensions libyaml-cpp-dev libeigen3-dev
    rm -rf /var/lib/apt/lists/*
    exec bash /arbiter-src/build_arbiter_service.sh --target '$TARGET' --output '/arbiter-out/$out_base'")
  note "building inside container $ROS_BASE_IMAGE (apt lane, network required)"
  "${run[@]}"
  # Root-owned outputs become the invoking user's.
  chown "$(id -u):$(id -g)" "$OUTPUT" 2>/dev/null || true
}

# build_cross_image: temporary-context docker build of the repo cross image.
build_cross_image() {
  local archive="$CACHE/onnxruntime-linux-aarch64-1.23.2.tgz"
  [ -f "$archive" ] || die "building $CROSS_IMAGE needs the pinned aarch64 archive at $archive; it could not be downloaded (see the message above)"
  rm -rf "$HOST_TMP/cross-ctx"
  mkdir -p "$HOST_TMP/cross-ctx/.cache"
  cp "$CROSS_DIR/Dockerfile" "$HOST_TMP/cross-ctx/Dockerfile"
  cp -R "$CROSS_DIR/container" "$HOST_TMP/cross-ctx/container"
  cp "$archive" "$HOST_TMP/cross-ctx/.cache/onnxruntime-linux-aarch64-1.23.2.tgz"
  local -a build=(docker build --platform linux/arm64
    -t "$CROSS_IMAGE"
    --build-arg "USER_UID=$(id -u)" --build-arg "USER_GID=$(id -g)"
    --build-arg "ONNXRUNTIME_SHA256=$ARM_ARCHIVE_SHA")
  local key
  for key in HTTP_PROXY HTTPS_PROXY NO_PROXY http_proxy https_proxy no_proxy; do
    [ -n "${!key:-}" ] && build+=(--build-arg "$key=${!key}")
  done
  build+=("$HOST_TMP/cross-ctx")
  "${build[@]}"
}

# post_host_checks: verify the produced archive from the host side (defense in
# depth for container lanes; also runs after direct builds).
post_host_checks() {
  [ -s "$OUTPUT" ] || die "expected package $OUTPUT was not produced"
  if python3 -c 'import yaml' >/dev/null 2>&1; then
    local arch="$BUILD_ARCH"
    [ "$TARGET" = "aarch64" ] && arch="aarch64"
    python3 "$PACKAGING_DIR/inspect-package.py" --archive "$OUTPUT" --name "$SERVICE_ID" --arch "$arch" \
      || die "host-side re-inspection of $OUTPUT failed"
  else
    note "WARNING: host python3 has no PyYAML; host-side manifest re-inspection skipped"
  fi
  note "done: $OUTPUT (sha256 $(sha256_of "$OUTPUT"))"
}

# ------------------------------------------------------------------- build (inner)

is_base_lib() {
  case "$1" in
    ld-linux*|libc.so*|libm.so*|libdl.so*|librt.so*|libpthread.so*|libstdc++.so*|libgcc_s.so*) return 0 ;;
    *) return 1 ;;
  esac
}

bundle_runtime_closure() {
  local root="$1" elf iteration offender_path offender_base
  command -v ldd >/dev/null 2>&1 || { note "WARNING: ldd unavailable; runtime closure bundling skipped"; return 0; }
  export LD_LIBRARY_PATH="/opt/ros/humble/lib:$root/app/ros/lib:$root/app/lib"
  for iteration in 1 2 3 4 5; do
    local -a offenders=()
    local -a elfs=("$root/app/bin/x2_tennis_arbiter_service")
    while IFS= read -r elf; do elfs+=("$elf"); done \
      < <(find "$root/app/ros" "$root/app/lib" -type f -name '*.so*' 2>/dev/null | LC_ALL=C sort)
    for elf in "${elfs[@]}"; do
      [ -f "$elf" ] || continue
      local missing
      missing="$(ldd "$elf" 2>/dev/null | grep -F 'not found' || true)"
      if [ -n "$missing" ]; then
        die "runtime dependency not found for ${elf#"$root"/}: $missing"
      fi
      while IFS= read -r offender_path; do
        [ -n "$offender_path" ] || continue
        case "$offender_path" in
          /opt/ros/humble/*) continue ;;
          "$root"/*) continue ;;
        esac
        offender_base="$(basename "$offender_path")"
        is_base_lib "$offender_base" && continue
        offenders+=("$offender_path")
      done < <(ldd "$elf" 2>/dev/null | awk '/=> \// {print $3}')
    done
    if [ "${#offenders[@]}" -eq 0 ]; then
      [ "$iteration" = 1 ] || note "runtime closure: stable after $iteration ldd passes"
      return 0
    fi
    printf '%s\n' "${offenders[@]}" | LC_ALL=C sort -u | while IFS= read -r offender_path; do
      note "runtime closure: bundling $(basename "$offender_path") from $offender_path"
      cp -Lf "$offender_path" "$root/app/lib/"
    done
  done
  die "runtime library closure did not converge after 5 ldd passes"
}

do_build() {
  note "target=$TARGET build_arch=$BUILD_ARCH output=$OUTPUT inner=${X2_ARBITER_SERVICE_INNER:-0}"
  local staged_arch lib_sha providers_sha
  if [ "$TARGET" = "aarch64" ]; then
    staged_arch="aarch64"; lib_sha="$ARM_LIB_SHA"; providers_sha="$ARM_PROVIDERS_SHA"
  else
    staged_arch="$BUILD_ARCH"; lib_sha="$X64_LIB_SHA"; providers_sha="$X64_PROVIDERS_SHA"
  fi

  # ---- direct-mode requirements --------------------------------------------
  local ros_setup="/opt/ros/humble/setup.bash"
  if [ ! -f "$ros_setup" ] && [ -z "${AMENT_PREFIX_PATH:-}" ]; then
    die "no /opt/ros/humble/setup.bash and AMENT_PREFIX_PATH is empty; a ROS 2 Humble environment is required (source /opt/ros/humble/setup.bash first, or run where docker can provide one)"
  fi
  command -v colcon >/dev/null 2>&1 || die "colcon is not on PATH"
  command -v g++ >/dev/null 2>&1 || die "g++ is not on PATH"
  command -v cmake >/dev/null 2>&1 || die "cmake is not on PATH"
  command -v python3 >/dev/null 2>&1 || die "python3 is not on PATH"
  command -v tar >/dev/null 2>&1 || die "tar is not on PATH"
  if [ -f "$ros_setup" ]; then
    set +u
    # shellcheck disable=SC1091
    source "$ros_setup" >/dev/null 2>&1 || source "$ros_setup"
    set -u
  else
    note "using the pre-sourced ROS environment (AMENT_PREFIX_PATH already set)"
  fi
  [ -n "${AMENT_PREFIX_PATH:-}" ] || die "sourcing $ros_setup did not produce a ROS environment (AMENT_PREFIX_PATH empty)"

  # ---- required inputs --------------------------------------------------------
  local -a missing=()
  local f
  [ -f "$CONTROLLER_DIR/package.xml" ] || missing+=("$CONTROLLER_DIR/package.xml")
  [ -f "$CONTROLLER_DIR/CMakeLists.txt" ] || missing+=("$CONTROLLER_DIR/CMakeLists.txt")
  [ -f "$AIMDK_DIR/package.xml" ] || missing+=("$AIMDK_DIR/package.xml")
  [ -f "$X2_MODULE_INTERFACES_DIR_RESOLVED/package.xml" ] || missing+=("x2_module_interfaces package (resolved: ${X2_MODULE_INTERFACES_DIR_RESOLVED:-none}; set X2_MODULE_INTERFACES_DIR)")
  for f in x2_tennis_hardware.yaml x2_native_profile.yaml; do
    [ -f "$CONTROLLER_DIR/config/hardware/$f" ] || missing+=("$CONTROLLER_DIR/config/hardware/$f")
  done
  for f in x2_velocity_tennis.onnx x2_velocity_standing_carry_vel.onnx x2_qianghuo_dr.onnx; do
    [ -s "$CONTROLLER_DIR/config/rl_model/$f" ] || missing+=("$CONTROLLER_DIR/config/rl_model/$f (policy model)")
  done
  for f in arbiter-service.yaml.in run-arbiter-service.sh.in preflight-sim.sh.in \
           preflight-aarch64.sh.in inspect-package.py ort-pins.txt; do
    [ -f "$PACKAGING_DIR/$f" ] || missing+=("$PACKAGING_DIR/$f")
  done
  [ -f "$REPO/docs/arbiter-adapter.html" ] || missing+=("$REPO/docs/arbiter-adapter.html")
  if [ "${#missing[@]}" -gt 0 ]; then
    printf 'build_arbiter_service: missing required inputs:\n' >&2
    printf '  %s\n' "${missing[@]}" >&2
    die "required inputs missing (list above); nothing was built"
  fi
  verify_ort_prefix "$X2_ORT_PREFIX" "$lib_sha" "$providers_sha" \
    || die "ONNX Runtime prefix $X2_ORT_PREFIX failed the pinned member sha256 check"

  # ---- build workspace ----------------------------------------------------------
  INNER_WS="$(mktemp -d "${TMPDIR:-/tmp}/x2tennis-ws-XXXXXX")"
  INNER_STAGE="$(mktemp -d "${TMPDIR:-/tmp}/x2tennis-stage-XXXXXX")"
  local ws_install svc
  if [ -n "${X2_ARBITER_SERVICE_INSTALL_PREFIX:-}" ]; then
    note "TEST HOOK: skipping colcon; using install prefix $X2_ARBITER_SERVICE_INSTALL_PREFIX"
    ws_install="$X2_ARBITER_SERVICE_INSTALL_PREFIX"
  else
    local jobs="${X2_BUILD_JOBS:-}"
    if [ -z "$jobs" ]; then
      jobs="$(nproc 2>/dev/null || echo 4)"
      if [ "$TARGET" = "aarch64" ]; then
        jobs=$(( jobs / 2 )); [ "$jobs" -gt 16 ] && jobs=16; [ "$jobs" -lt 1 ] && jobs=1
      fi
    fi
    export ONNXRUNTIME_ROOT="$X2_ORT_PREFIX"
    note "colcon workspace at $INNER_WS (aimdk_msgs + x2_module_interfaces + x2_rl_deploy_controller, jobs=$jobs)"
    # Two-stage build into ONE merged prefix (the pattern of the Arbiter repo's
    # own Dockerfile.aarch64): x2_rl_deploy_controller's package.xml does NOT
    # depend on x2_module_interfaces (so native builds of this repository alone
    # keep working), therefore a single --packages-up-to would skip the message
    # package. Build the message layer first, source it, then build the
    # controller against it so find_package(x2_module_interfaces) succeeds and
    # the x2_tennis_arbiter_service target is created.
    colcon --log-base "$INNER_WS/log" build \
      --base-paths "$AIMDK_DIR" "$X2_MODULE_INTERFACES_DIR_RESOLVED" \
      --build-base "$INNER_WS/build" --install-base "$INNER_WS/install" \
      --merge-install \
      --packages-up-to x2_module_interfaces \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
                   -DCMAKE_BUILD_PARALLEL_LEVEL="$jobs"
    set +u
    # shellcheck disable=SC1091
    source "$INNER_WS/install/setup.bash"
    set -u
    colcon --log-base "$INNER_WS/log" build \
      --base-paths "$CONTROLLER_DIR" \
      --build-base "$INNER_WS/build" --install-base "$INNER_WS/install" \
      --merge-install \
      --packages-select x2_rl_deploy_controller \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
                   -DCMAKE_BUILD_PARALLEL_LEVEL="$jobs"
    ws_install="$INNER_WS/install"
  fi
  svc="$ws_install/lib/x2_rl_deploy_controller/x2_tennis_arbiter_service"
  [ -f "$svc" ] || die "the colcon install tree has no lib/x2_rl_deploy_controller/x2_tennis_arbiter_service; the Arbiter entry target is missing from x2_controller/x2_rl_deploy_controller (adapter integration incomplete)"
  # All three packages must be present in the merged prefix: without the
  # x2_module_interfaces typesupport the service could not publish ControlCommand.
  for pkg in aimdk_msgs x2_module_interfaces x2_rl_deploy_controller; do
    [ -f "$ws_install/share/$pkg/package.xml" ] \
      || die "install prefix $ws_install is missing package $pkg (colcon discovery regression)"
  done
  [ -f "$ws_install/lib/libx2_module_interfaces__rosidl_typesupport_cpp.so" ] \
    || die "install prefix $ws_install lacks the x2_module_interfaces typesupport libraries"

  # ---- stage ----------------------------------------------------------------------
  local display_name R
  display_name="${X2_TENNIS_DISPLAY_NAME:-x2-tennis-controller-deploy}"
  R="$INNER_STAGE/$SERVICE_ID"
  mkdir -p "$R/bin" "$R/app/bin" "$R/app/config/hardware" "$R/app/config/rl_model" "$R/app/lib" "$R/app/ros"

  sed -e "s|@DISPLAY_NAME@|$display_name|g" "$PACKAGING_DIR/arbiter-service.yaml.in" > "$R/arbiter-service.yaml"
  if [ "$TARGET" = "sim" ]; then
    sed -e "s|@PKG_ARCH@|$staged_arch|g" "$PACKAGING_DIR/preflight-sim.sh.in" > "$R/preflight.sh"
  else
    sed -e "s|@PKG_ARCH@|aarch64|g" "$PACKAGING_DIR/preflight-aarch64.sh.in" > "$R/preflight.sh"
  fi
  chmod 755 "$R/preflight.sh"
  cp -p "$REPO/docs/arbiter-adapter.html" "$R/README.html"
  cp -p "$PACKAGING_DIR/run-arbiter-service.sh.in" "$R/bin/run-arbiter-service.sh"
  chmod 755 "$R/bin/run-arbiter-service.sh"

  cp -p "$svc" "$R/app/bin/x2_tennis_arbiter_service"
  chmod 755 "$R/app/bin/x2_tennis_arbiter_service"
  cp -p "$CONTROLLER_DIR/config/hardware/x2_tennis_hardware.yaml" "$R/app/config/hardware/"
  cp -p "$CONTROLLER_DIR/config/hardware/x2_native_profile.yaml" "$R/app/config/hardware/"
  for f in x2_velocity_tennis.onnx x2_velocity_standing_carry_vel.onnx x2_qianghuo_dr.onnx; do
    cp -p "$CONTROLLER_DIR/config/rl_model/$f" "$R/app/config/rl_model/"
  done

  # ONNX Runtime shared libraries; the .so.1/.so names materialize as real copies.
  cp -L -p "$X2_ORT_PREFIX/lib/libonnxruntime.so.1.23.2" "$R/app/lib/libonnxruntime.so.1.23.2"
  cp -p "$R/app/lib/libonnxruntime.so.1.23.2" "$R/app/lib/libonnxruntime.so.1"
  cp -p "$R/app/lib/libonnxruntime.so.1.23.2" "$R/app/lib/libonnxruntime.so"
  cp -L -p "$X2_ORT_PREFIX/lib/libonnxruntime_providers_shared.so" "$R/app/lib/"
  [ "$(sha256_of "$R/app/lib/libonnxruntime.so.1.23.2")" = "$lib_sha" ] \
    || die "staged libonnxruntime.so.1.23.2 does not match the pinned sha256"

  # ROS userland: merged colcon install prefix (aimdk_msgs + x2_module_interfaces
  # + x2_rl_deploy_controller), every link materialized by cp -L.
  cp -R -L -p "$ws_install/." "$R/app/ros/"

  # The Python binding subtree (local/lib/python3.10/dist-packages) serves python
  # clients only; the managed entry is a C++ node whose typesupport libraries live
  # in app/ros/lib. rosidl_generator_py also BAKES the build prefix into its .so
  # (its resource lookup), which would both leak the build machine's temp path and
  # break relocation — so the whole local/ tree is dropped rather than patched.
  rm -rf "$R/app/ros/local"

  # colcon's setup scripts — prefix-level AND per-package share/<pkg>/ fragments
  # (setup.*, local_setup.*, _local_setup_util_*) — bake the build-time absolute
  # prefix into themselves. The wrapper never sources them (it exports
  # AMENT_PREFIX_PATH / LD_LIBRARY_PATH from package-relative paths per the
  # package profile), so they are dropped instead of rewritten: a stale absolute
  # prefix in a sourced script is worse than no script. The relative-path
  # package.dsv/hook descriptors stay; they carry no prefix.
  find "$R/app/ros" -type f \( -name 'setup.sh' -o -name 'setup.bash' \
    -o -name 'setup.zsh' -o -name 'setup.ps1' \
    -o -name 'local_setup.sh' -o -name 'local_setup.bash' \
    -o -name 'local_setup.zsh' -o -name 'local_setup.ps1' \
    -o -name 'package.sh' -o -name 'package.bash' \
    -o -name 'package.zsh' -o -name 'package.ps1' \
    -o -name '_local_setup_util_sh.py' -o -name '_local_setup_util_ps1.py' \) -delete

  # The ament parent_prefix_path index markers store the BUILD prefix verbatim
  # (one path per line); only colcon's setup chaining reads them, which this
  # package never runs. The package markers under resource_index/packages stay.
  rm -rf "$R/app/ros/share/ament_index/resource_index/parent_prefix_path"

  # Python bytecode caches embed the absolute build-tree path of the machine that
  # compiled them (.pyc carry their source path); drop them — CPython regenerates
  # or simply runs without the cache, and the leak check below stays meaningful.
  find "$R/app/ros" -type d -name '__pycache__' -prune -exec rm -rf {} +
  find "$R/app/ros" -type f -name '*.pyc' -delete

  # No empty directories in the archive.
  while [ -n "$(find "$R" -mindepth 1 -type d -empty -print -quit)" ]; do
    find "$R" -mindepth 1 -type d -empty -delete
  done

  # ---- runtime closure --------------------------------------------------------------
  if [ "$BUILD_ARCH" = "$staged_arch" ]; then
    bundle_runtime_closure "$R"
  else
    note "WARNING: build arch $BUILD_ARCH != package arch $staged_arch; ldd closure skipped here"
  fi

  # ---- staged-tree verification -------------------------------------------------------
  # Leak policy: machine-unique build paths (temp workspace/staging) must not
  # appear in ANY file. Stable container mount names and the source checkout
  # paths may legitimately survive inside ELF binaries as inert __FILE__
  # strings from rcutils logging macros (the binary carries no RPATH; the
  # wrapper resolves everything from package paths), but they must never appear
  # in scripts, configs, or the manifest — those are checked as text leaks.
  python3 "$PACKAGING_DIR/inspect-package.py" --stage "$INNER_STAGE" --name "$SERVICE_ID" --arch "$staged_arch" \
    --leak "$INNER_WS" --leak "$INNER_STAGE" \
    --leak-text /arbiter-src --leak-text /arbiter-iface --leak-text /arbiter-ort \
    --leak-text /arbiter-out --leak-text "$X2_ORT_PREFIX" \
    --leak-text "$REPO" --leak-text "$X2_MODULE_INTERFACES_DIR_RESOLVED" \
    || die "staged package tree rejected by packaging/inspect-package.py (message above)"

  # ---- tar + atomic replace -----------------------------------------------------------
  local out_dir out_base
  out_dir="$(dirname "$OUTPUT")"; out_base="$(basename "$OUTPUT")"
  mkdir -p "$out_dir"
  INNER_TMP_TAR="$out_dir/.$out_base.inflight.$$"
  tar -C "$INNER_STAGE" --sort=name --owner=0 --group=0 --numeric-owner \
      -czf "$INNER_TMP_TAR" "$SERVICE_ID"
  python3 "$PACKAGING_DIR/inspect-package.py" --archive "$INNER_TMP_TAR" --name "$SERVICE_ID" --arch "$staged_arch" \
    || { INNER_TMP_TAR=""; die "final tar.gz rejected by packaging/inspect-package.py"; }
  mv -f "$INNER_TMP_TAR" "$OUTPUT"
  INNER_TMP_TAR=""
  note "package written: $OUTPUT ($(du -h "$OUTPUT" | awk '{print $1}'))"
}

# ------------------------------------------------------------------------- main

resolve_module_interfaces_dir \
  || die "cannot find x2_module_interfaces (the Arbiter checkout package with msg/ControlCommand.msg).
       Set X2_MODULE_INTERFACES_DIR, provide /workspace/x2_module_interfaces, or keep the default
       checkout at $X2_MODULE_INTERFACES_DEFAULT_HOST. The Arbiter repository is never written to."

if [ "${X2_ARBITER_SERVICE_INNER:-0}" = "1" ]; then
  # Inner (container) run: the outer invocation already resolved and verified the
  # pinned ONNX Runtime prefix and mounted it read-only at X2_ORT_PREFIX.
  : "${X2_ORT_PREFIX:?inner run without X2_ORT_PREFIX}"
  staged_check_lib_sha="$([ "$TARGET" = "aarch64" ] && echo "$ARM_LIB_SHA" || echo "$X64_LIB_SHA")"
  staged_check_providers_sha="$([ "$TARGET" = "aarch64" ] && echo "$ARM_PROVIDERS_SHA" || echo "$X64_PROVIDERS_SHA")"
  verify_ort_prefix "$X2_ORT_PREFIX" "$staged_check_lib_sha" "$staged_check_providers_sha" \
    || die "inner run: mounted ONNX Runtime prefix $X2_ORT_PREFIX failed the pinned member sha256 check"
  note "ONNX Runtime prefix (mounted): $X2_ORT_PREFIX"
  note "x2_module_interfaces: $X2_MODULE_INTERFACES_DIR_RESOLVED"
  do_build
  post_host_checks
  exit 0
fi

obtain_ort_prefix
X2_ORT_PREFIX="$ORT_PREFIX"
export X2_ORT_PREFIX
note "ONNX Runtime prefix: $X2_ORT_PREFIX"
note "x2_module_interfaces: $X2_MODULE_INTERFACES_DIR_RESOLVED"

if [ "$TARGET" = "aarch64" ]; then
  if docker_usable; then
    if image_exists "$CROSS_IMAGE"; then
      note "using the repository cross image $CROSS_IMAGE (see packaging/AARCH64-NOTES.md)"
      run_inner_in_container "$CROSS_IMAGE"
      post_host_checks
      exit 0
    fi
    if arm64_smoke "$ROS_BASE_IMAGE"; then
      note "no $CROSS_IMAGE; falling back to $ROS_BASE_IMAGE under QEMU (offline; build deps verified present)"
      run_inner_in_container "$ROS_BASE_IMAGE" --platform linux/arm64
      post_host_checks
      exit 0
    fi
    if network_alive; then
      build_cross_image
      run_inner_in_container "$CROSS_IMAGE"
      post_host_checks
      exit 0
    fi
    die "aarch64 target needs docker with $CROSS_IMAGE, an arm64-runnable $ROS_BASE_IMAGE, or network to build the cross image (QEMU binfmt: cross-aarch64/enable-qemu.sh)"
  fi
  die "aarch64 target requires docker (QEMU arm64 build container); docker is unavailable or the daemon is not reachable"
fi

# sim target
if docker_usable; then
  if image_exists "$SIM_IMAGE" && [ "$(image_arch "$SIM_IMAGE")" = "$BUILD_ARCH" ]; then
    run_inner_in_container "$SIM_IMAGE"
    post_host_checks
    exit 0
  fi
  if network_alive; then
    run_sim_apt_lane
    post_host_checks
    exit 0
  fi
fi
note "docker unavailable or no usable image and no network; falling back to a direct colcon build"
do_build
post_host_checks
