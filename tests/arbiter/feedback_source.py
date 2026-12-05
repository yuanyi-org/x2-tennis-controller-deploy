#!/usr/bin/env python3
"""Fake HAL feedback source and shared helpers for the Arbiter adapter test.

Modes (first positional argument):

  publish   500 Hz aimdk_msgs/JointStateArray on /x2_sim/hal/joint/<group>/state
            at the joint_default carry pose of a controller config, both IMUs
            (/x2_sim/hal/imu/{torso,chest}/state) and a ~15 Hz ball estimate
            (geometry_msgs/PointStamped) on the config's stereo topic.
            Prints one FEEDBACK_READY json line on stdout, then publishes
            until the duration elapses or a signal arrives.
  observe   Runs a controller binary with --observe-only for a few seconds in
            an isolated ROS domain and asserts from an rclpy observer that it
            creates ZERO publishers on every /aima and /x2_sim HAL joint
            command topic (native regression, no robot).
  selftest  Publishes for ~2 s and counts what an in-process subscriber
            receives; prints a json verdict (no external processes).

This module also hosts the small helpers shared with protocol_probe.py and
sim2sim_business.py: the joint_default pose reader, a YAML-subset fallback for
manifests when PyYAML is absent from the test image, the service manifest
loader, and the managed-console unix-socket client. The module must therefore
stay importable without side effects; publishing only starts in __main__.
"""

import argparse
import json
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import sys
import threading
import time

SIM_PREFIX = "/x2_sim/hal"
GROUPS = ("leg", "arm", "waist", "head")
IMUS = ("torso", "chest")
DEFAULT_BALL_TOPIC = "/x2/tennis/ball_camera"
CARRY_POINT = (0.8, 0.15, 0.6)  # metres, camera optical frame, always in front


# --------------------------------------------------------------------------
# joint_default pose block (config/hardware/x2_tennis_hardware.yaml)
# --------------------------------------------------------------------------

def read_pose_block(config_path):
    """Return the ordered {model_joint_name: radians} map under joint_default.pose.

    The block is flat (name: float), so an indentation-scoped reader is enough
    and no YAML dependency is required.
    """
    lines = Path(config_path).read_text().splitlines()
    pose = {}
    state = 0  # 0 seek joint_default, 1 seek pose, 2 read entries
    pose_indent = 0
    for raw in lines:
        if not raw.strip() or raw.lstrip().startswith("#"):
            continue
        indent = len(raw) - len(raw.lstrip())
        text = raw.strip()
        if state == 0:
            if text == "joint_default:":
                state = 1
            continue
        if state == 1:
            if text.startswith("pose:"):
                pose_indent = indent
                state = 2
            elif indent == 0:
                break
            continue
        if state == 2:
            if indent <= pose_indent:
                break
            match = re.fullmatch(r"([A-Za-z0-9_]+):\s*(-?[0-9.eE+-]+)\s*(?:#.*)?", text)
            if not match:
                raise ValueError(f"unexpected joint_default.pose line: {raw!r}")
            pose[match.group(1)] = float(match.group(2))
    if len(pose) != 31:
        raise ValueError(f"joint_default.pose has {len(pose)} joints, expected 31")
    return pose


def joint_group(name):
    """Map a model joint name (left_hip_pitch_joint) to its HAL group."""
    if name.startswith(("left_hip_", "right_hip_", "left_knee", "right_knee",
                        "left_ankle_", "right_ankle_")):
        return "leg"
    if name.startswith("waist_"):
        return "waist"
    if name.startswith(("left_shoulder_", "right_shoulder_", "left_elbow",
                        "right_elbow", "left_wrist_", "right_wrist_")):
        return "arm"
    if name.startswith("head_"):
        return "head"
    raise ValueError(f"unknown joint group for {name!r}")


def grouped_joints(pose):
    groups = {group: [] for group in GROUPS}
    for name in pose:
        groups[joint_group(name)].append(name)
    for group, names in groups.items():
        if not names:
            raise ValueError(f"no joints for group {group}")
    return groups


# --------------------------------------------------------------------------
# YAML subset fallback (manifests only); PyYAML is used when importable
# --------------------------------------------------------------------------

def _yaml_scalar(text):
    value = text.strip()
    if not value:
        return None
    if len(value) >= 2 and value[0] == value[-1] and value[0] in "'\"":
        return value[1:-1]
    lowered = value.lower()
    if lowered in ("true", "yes"):
        return True
    if lowered in ("false", "no"):
        return False
    if lowered in ("null", "~"):
        return None
    try:
        return int(value)
    except ValueError:
        pass
    try:
        return float(value)
    except ValueError:
        pass
    return value


def _split_flow(body):
    parts, depth, quote, current = [], 0, "", ""
    for char in body:
        if quote:
            current += char
            if char == quote:
                quote = ""
            continue
        if char in "'\"":
            quote = char
            current += char
        elif char in "[{":
            depth += 1
            current += char
        elif char in "]}":
            depth -= 1
            current += char
        elif char == "," and depth == 0:
            parts.append(current)
            current = ""
        else:
            current += char
    if current.strip():
        parts.append(current)
    return parts


def _yaml_flow(text):
    value = text.strip()
    if value.startswith("[") and value.endswith("]"):
        return [_yaml_flow(item) for item in _split_flow(value[1:-1])]
    if value.startswith("{") and value.endswith("}"):
        result = {}
        for item in _split_flow(value[1:-1]):
            key, _, rest = item.partition(":")
            result[key.strip()] = _yaml_flow(rest)
        return result
    return _yaml_scalar(value)


def _strip_comment(text):
    quote = ""
    for index, char in enumerate(text):
        if quote:
            if char == quote:
                quote = ""
        elif char in "'\"":
            quote = char
        elif char == "#" and (index == 0 or text[index - 1] in " \t"):
            return text[:index]
    return text


def _parse_block(lines, start, indent):
    if start >= len(lines):
        return None, start
    if lines[start].lstrip().startswith("- "):
        items = []
        index = start
        while index < len(lines):
            line = lines[index]
            current = len(line) - len(line.lstrip())
            if current != indent or not line.lstrip().startswith("- "):
                break
            entry = _strip_comment(line.lstrip()[2:]).strip()
            if not entry:
                items.append(None)
            elif ":" in entry and not entry.startswith(("[", "{", "'", '"')):
                # A nested mapping introduced by a list entry; not needed by
                # the manifests this fallback serves, so fail loudly instead
                # of guessing.
                raise ValueError(f"unsupported YAML list-of-maps entry: {line!r}")
            else:
                items.append(_yaml_flow(entry))
            index += 1
        return items, index
    mapping = {}
    index = start
    while index < len(lines):
        line = lines[index]
        current = len(line) - len(line.lstrip())
        if current != indent:
            if current < indent:
                break
            raise ValueError(f"unexpected YAML indentation: {line!r}")
        text = _strip_comment(line).strip()
        if not text or text.startswith("#"):
            index += 1
            continue
        key, sep, rest = text.partition(":")
        if not sep:
            raise ValueError(f"unsupported YAML line: {line!r}")
        key = key.strip()
        rest = rest.strip()
        if rest:
            mapping[key] = _yaml_flow(rest)
            index += 1
            continue
        index += 1
        if index < len(lines):
            nxt = lines[index]
            next_indent = len(nxt) - len(nxt.lstrip())
            if next_indent > indent:
                mapping[key], index = _parse_block(lines, index, next_indent)
                continue
        mapping[key] = None
    return mapping, index


def mini_yaml_load(text):
    """Load the YAML subset used by arbiter-service.yaml manifests."""
    lines = [line.rstrip() for line in text.splitlines()
             if line.strip() and not line.lstrip().startswith("#")]
    if not lines:
        return {}
    value, _ = _parse_block(lines, 0, len(lines[0]) - len(lines[0].lstrip()))
    return value


def yaml_load(text):
    try:
        import yaml
    except ImportError:
        return mini_yaml_load(text)
    return yaml.safe_load(text)


SERVICE_NAME_RE = re.compile(r"^[a-z][a-z0-9_]{0,63}$")


def manifest_from_archive(path, expected_name):
    """Load and shape-check <root>/arbiter-service.yaml from a package tarball."""
    import tarfile
    with tarfile.open(path, "r:gz") as archive:
        files = [m for m in archive if m.isfile()
                 and m.name.endswith("/arbiter-service.yaml")
                 and len(Path(m.name).parts) == 2]
        assert len(files) == 1, "package must contain one root/arbiter-service.yaml"
        manifest = yaml_load(archive.extractfile(files[0]).read().decode())
    assert isinstance(manifest, dict) and SERVICE_NAME_RE.fullmatch(
        str(manifest.get("name", ""))), manifest
    assert manifest["name"] == expected_name, (manifest.get("name"), expected_name)
    assert manifest.get("default_entry_policy") in manifest.get("entry_policies", []), manifest
    assert manifest.get("control_topic") == f"/{expected_name}/control_cmd", manifest
    assert manifest.get("entry") == "bin/run-arbiter-service.sh", manifest
    return manifest


def load_manifest_file(path):
    manifest = yaml_load(Path(path).read_text())
    assert isinstance(manifest, dict) and SERVICE_NAME_RE.fullmatch(
        str(manifest.get("name", ""))), manifest
    return manifest


# --------------------------------------------------------------------------
# managed console client (unix socket keyboard surface)
# --------------------------------------------------------------------------

class ConsoleClient:
    """Bytes-to-keys client for the adapter's managed console socket.

    INTEGRATION: the runtime adapter exposes <package root>/app/console.sock
    (design: $X2_TENNIS_CONSOLE_SOCKET else <cwd>/console.sock with cwd=app/).
    Bytes are delivered to the same handlers as the native keyboard loop.
    """

    def __init__(self, transcript):
        self.transcript = transcript
        self.socket = None

    def connect(self, path, timeout=15.0):
        deadline = time.monotonic() + timeout
        last = None
        while time.monotonic() < deadline:
            try:
                sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
                sock.settimeout(2.0)
                sock.connect(str(path))
                self.socket = sock
                self._log(f"connected {path}")
                return sock
            except OSError as error:
                last = error
                try:
                    sock.close()
                except OSError:
                    pass
                time.sleep(0.2)
        raise AssertionError(f"console socket never appeared at {path}: {last}")

    def send_key(self, key, hold_s=0.15):
        assert self.socket is not None
        self.socket.sendall(key.encode())
        self._log(f"sent {key!r}")
        time.sleep(hold_s)

    def close(self):
        if self.socket is not None:
            try:
                self.socket.shutdown(socket.SHUT_WR)
            except OSError:
                pass
            self.socket.close()
            self.socket = None
            self._log("closed")

    def _log(self, text):
        self.transcript.write(f"{time.strftime('%H:%M:%S')} {text}\n")
        self.transcript.flush()


# --------------------------------------------------------------------------
# publish mode
# --------------------------------------------------------------------------

def wall_stamp(header):
    now_ns = time.time_ns()
    header.stamp.sec = now_ns // 1_000_000_000
    header.stamp.nanosec = now_ns % 1_000_000_000


def start_publishers(node, pose, rate, ball_rate, stop, stats, ball_topic):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from aimdk_msgs.msg import JointState, JointStateArray
    from sensor_msgs.msg import Imu
    from geometry_msgs.msg import PointStamped

    groups = grouped_joints(pose)
    joint_pubs = {}
    for group, names in groups.items():
        joint_pubs[group] = node.create_publisher(
            JointStateArray, f"{SIM_PREFIX}/joint/{group}/state", qos_profile_sensor_data)
    imu_pubs = {part: node.create_publisher(
        Imu, f"{SIM_PREFIX}/imu/{part}/state", qos_profile_sensor_data) for part in IMUS}
    ball_pub = node.create_publisher(PointStamped, ball_topic, qos_profile_sensor_data)

    def publish_forever():
        period = 1.0 / rate
        ball_period = 1.0 / ball_rate
        next_tick = time.monotonic()
        next_ball = time.monotonic()
        while not stop.is_set():
            now = time.monotonic()
            if now >= next_tick:
                for group, names in groups.items():
                    message = JointStateArray()
                    wall_stamp(message.header)
                    message.joints = [
                        JointState(name=name, position=pose[name], velocity=0.0,
                                   effort=0.0, error_code=0) for name in names]
                    joint_pubs[group].publish(message)
                    stats[f"joint_{group}"] = stats.get(f"joint_{group}", 0) + 1
                for part in IMUS:
                    imu = Imu()
                    wall_stamp(imu.header)
                    imu.orientation.w = 1.0
                    imu.linear_acceleration.z = 9.81
                    imu_pubs[part].publish(imu)
                    stats[f"imu_{part}"] = stats.get(f"imu_{part}", 0) + 1
                next_tick += period
                if next_tick < now:
                    next_tick = now + period
            if now >= next_ball:
                ball = PointStamped()
                wall_stamp(ball.header)
                ball.point.x, ball.point.y, ball.point.z = CARRY_POINT
                ball_pub.publish(ball)
                stats["ball"] = stats.get("ball", 0) + 1
                next_ball += ball_period
                if next_ball < now:
                    next_ball = now + ball_period
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(max(0.0, min(next_tick, next_ball) - time.monotonic()))

    thread = threading.Thread(target=publish_forever, daemon=True)
    thread.start()
    return thread


def run_publish(args):
    import rclpy
    pose = read_pose_block(args.config)
    groups = grouped_joints(pose)
    stats = {}
    stop = threading.Event()
    rclpy.init()
    node = rclpy.create_node("x2_adapter_test_feedback_source")
    ball_topic = args.ball_topic
    try:
        thread = start_publishers(node, pose, args.rate, args.ball_rate, stop, stats, ball_topic)
        print(json.dumps({"FEEDBACK_READY": True, "groups": {k: len(v) for k, v in groups.items()},
                          "ball_topic": ball_topic, "rate": args.rate}), flush=True)
        deadline = time.monotonic() + args.duration
        log_path = Path(args.log) if args.log else None
        next_log = time.monotonic() + 2.0
        while time.monotonic() < deadline and not stop.is_set():
            time.sleep(0.2)
            if log_path and time.monotonic() >= next_log:
                next_log += 2.0
                log_path.write_text(json.dumps(stats, indent=1) + "\n")
    finally:
        stop.set()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if log_path:
        log_path.write_text(json.dumps(stats, indent=1) + "\n")
    return 0


# --------------------------------------------------------------------------
# observe mode
# --------------------------------------------------------------------------

COMMAND_TOPICS = ([f"/aima/hal/joint/{group}/command" for group in GROUPS] +
                  [f"{SIM_PREFIX}/joint/{group}/command" for group in GROUPS])


def run_observe(args):
    import rclpy
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(args.domain)
    env["ROS_LOCALHOST_ONLY"] = "1"
    env.pop("CYCLONEDDS_URI", None)
    os.environ["ROS_DOMAIN_ID"] = env["ROS_DOMAIN_ID"]
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ.pop("CYCLONEDDS_URI", None)
    cwd = Path(args.cwd)
    cwd.mkdir(parents=True, exist_ok=True)
    log_path = Path(args.log)
    verdict = {"binary": str(args.binary), "config": str(args.config), "domain": args.domain,
               "samples": [], "exit_code": None, "zero_publisher_assertion": False,
               "passed": False}
    with log_path.open("w") as run_log:
        process = subprocess.Popen([str(args.binary), "--observe-only", str(args.config)],
                                   cwd=str(cwd), env=env, stdout=run_log,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        rclpy.init()
        node = rclpy.create_node("x2_adapter_test_observe_probe")
        try:
            deadline = time.monotonic() + args.seconds
            while time.monotonic() < deadline:
                if process.poll() is not None:
                    verdict["exited_early"] = True
                    break
                sample = {topic: node.count_publishers(topic) for topic in COMMAND_TOPICS}
                sample["t"] = round(time.monotonic(), 3)
                verdict["samples"].append(sample)
                rclpy.spin_once(node, timeout_sec=0.2)
            process.send_signal(signal.SIGINT)
            try:
                verdict["exit_code"] = process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                process.kill()
                verdict["exit_code"] = process.wait(timeout=5)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    run_text = log_path.read_text(errors="replace")
    verdict["zero_publisher_assertion"] = \
        "zero command publishers constructed" in run_text
    verdict["all_counts_zero"] = all(
        all(sample[topic] == 0 for topic in COMMAND_TOPICS)
        for sample in verdict["samples"])
    verdict["samples_taken"] = len(verdict["samples"])
    verdict["exit_ok"] = verdict["exit_code"] in (0, 130)
    verdict["passed"] = (verdict["all_counts_zero"] and verdict["samples_taken"] >= 10
                         and verdict["zero_publisher_assertion"] and verdict["exit_ok"])
    Path(args.out).write_text(json.dumps(verdict, indent=1) + "\n")
    if not verdict["passed"]:
        print(json.dumps(verdict, indent=1), file=sys.stderr)
        return 1
    return 0


# --------------------------------------------------------------------------
# selftest mode
# --------------------------------------------------------------------------

def run_selftest(args):
    import secrets
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from aimdk_msgs.msg import JointStateArray
    from sensor_msgs.msg import Imu
    from geometry_msgs.msg import PointStamped

    os.environ["ROS_DOMAIN_ID"] = str(secrets.randbelow(130) + 100)
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    pose = read_pose_block(args.config)
    groups = grouped_joints(pose)
    counts = {}
    rclpy.init()
    node = rclpy.create_node("x2_adapter_test_feedback_selftest")
    ball_topic = args.ball_topic

    def bump(key):
        counts[key] = counts.get(key, 0) + 1

    for group in GROUPS:
        node.create_subscription(
            JointStateArray, f"{SIM_PREFIX}/joint/{group}/state",
            lambda msg, group=group: bump(f"joint_{group}"), qos_profile_sensor_data)
    for part in IMUS:
        node.create_subscription(
            Imu, f"{SIM_PREFIX}/imu/{part}/state",
            lambda msg, part=part: bump(f"imu_{part}"), qos_profile_sensor_data)
    node.create_subscription(PointStamped, ball_topic,
                             lambda msg: bump("ball"), qos_profile_sensor_data)
    stop = threading.Event()
    stats = {}
    thread = start_publishers(node, pose, args.rate, args.ball_rate, stop, stats, ball_topic)
    deadline = time.monotonic() + args.duration
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        stop.set()
        thread.join(timeout=3)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    result = {
        "received": counts,
        "published": stats,
        "duration_s": args.duration,
        "ros_domain_id": os.environ["ROS_DOMAIN_ID"],
        "expect": {f"joint_{group}": 100 for group in GROUPS},
        "expect_imu": 50,
        "expect_ball": 5,
    }
    ok = all(counts.get(f"joint_{group}", 0) >= 100 for group in GROUPS)
    ok &= all(counts.get(f"imu_{part}", 0) >= 50 for part in IMUS)
    ok &= counts.get("ball", 0) >= 5
    result["passed"] = bool(ok)
    print(json.dumps(result, indent=1))
    return 0 if ok else 1


# --------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["publish", "observe", "selftest"])
    parser.add_argument("--config", type=Path, required=True,
                        help="controller hardware config with joint_default.pose")
    parser.add_argument("--duration", type=float, default=600.0)
    parser.add_argument("--rate", type=float, default=500.0)
    parser.add_argument("--ball-rate", type=float, default=15.0)
    parser.add_argument("--ball-topic", default=DEFAULT_BALL_TOPIC)
    parser.add_argument("--log", type=Path)
    parser.add_argument("--binary", type=Path, help="observe mode: controller binary")
    parser.add_argument("--cwd", type=Path, help="observe mode: working directory")
    parser.add_argument("--seconds", type=float, default=6.0, help="observe mode duration")
    parser.add_argument("--domain", type=int, default=0, help="observe mode ROS domain")
    parser.add_argument("--out", type=Path, help="observe mode json output")
    args = parser.parse_args()
    if args.mode == "publish":
        return run_publish(args)
    if args.mode == "observe":
        return run_observe(args)
    return run_selftest(args)


if __name__ == "__main__":
    sys.exit(main())
