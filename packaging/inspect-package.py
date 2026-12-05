#!/usr/bin/env python3
"""Static package inspector for the x2_tennis_controller_deploy Arbiter bundle.

Two modes:

  --stage DIR    check the staged (still unpacked) package tree before tarring;
                 additionally rejects empty directories and absolute-path leaks.
  --archive FILE re-check the final .tar.gz exactly like the pipeline gate
                 (automation/service_adapter/pipeline.py :: inspect_bundle), so a
                 packaging failure is caught at build time, not in the gate.

Both modes enforce the internal package profile from
docs/agent-service-integration/spec.html section 4: single top-level directory
named after the manifest ``name``, root files exactly arbiter-service.yaml /
preflight.sh / README.html, root directories at most bin/ and app/, executable
preflight.sh and bin/run-arbiter-service.sh, no symlinks or hardlinks, no
setuid/setgid bits, no device/FIFO entries, entry and size caps, no unresolved
Git LFS pointers, and one ELF e_machine value for every ELF file.

Exit status 0 = package passes; nonzero (with a diagnostic on stderr) = reject.
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import re
import stat
import sys

try:
    import yaml
except ImportError:  # pragma: no cover - every supported build env has PyYAML
    yaml = None

MACHINE_BY_ARCH = {"x86_64": 62, "aarch64": 183}
LFS_POINTER = b"version https://git-lfs.github.com/spec/v1\n"
MAX_ENTRIES = 20_000
MAX_TOTAL = 8 * 1024 ** 3
ALLOWED_MANIFEST_KEYS = {"schema_version", "name", "display_name", "entry",
                         "arguments", "control_topic", "entry_policies",
                         "default_entry_policy", "handover", "web_ui"}
HANDOVER_MODES = {"Passive", "Damping", "FixStand", "Velocity", "Tracking"}


class Reject(Exception):
    pass


def elf_machine_of(head: bytes) -> int | None:
    if len(head) < 20 or head[:4] != b"\x7fELF":
        return None
    endian = "little" if head[5] == 1 else "big"
    return int.from_bytes(head[18:20], endian)


def valid_web_ui(value) -> bool:
    if not isinstance(value, dict) or "port" not in value or set(value) - {"port", "path"}:
        return False
    port = value["port"]
    path = value.get("path", "/")
    return (type(port) is int and 1 <= port <= 65535
            and isinstance(path, str) and path.startswith("/")
            and not path.startswith("//") and len(path.encode("utf-8")) <= 1024
            and not any(ord(char) <= 32 or ord(char) == 127
                        or char in "\\?#" for char in path))


def unique_load(text: bytes):
    if yaml is None:
        raise Reject("PyYAML unavailable; cannot parse arbiter-service.yaml")
    import yaml as yaml_module

    class UniqueLoader(yaml_module.SafeLoader):
        pass

    def unique_mapping(loader, node):
        mapping = {}
        for key_node, value_node in node.value:
            key = loader.construct_object(key_node)
            if key in mapping:
                raise Reject(f"duplicate YAML key: {key}")
            mapping[key] = loader.construct_object(value_node)
        return mapping

    UniqueLoader.add_constructor(
        yaml_module.resolver.BaseResolver.DEFAULT_MAPPING_TAG, unique_mapping)
    return yaml_module.load(text, Loader=UniqueLoader)


def check_manifest(name: str, manifest) -> None:
    if not isinstance(manifest, dict):
        raise Reject("manifest is not a mapping")
    if set(manifest) - ALLOWED_MANIFEST_KEYS:
        raise Reject(f"manifest has unknown keys: {sorted(set(manifest) - ALLOWED_MANIFEST_KEYS)}")
    if manifest.get("schema_version") != 1 or manifest.get("name") != name:
        raise Reject("manifest schema_version/name mismatch")
    if not isinstance(manifest.get("display_name"), str) or not manifest["display_name"]:
        raise Reject("manifest display_name missing")
    if manifest.get("entry") != "bin/run-arbiter-service.sh":
        raise Reject("manifest entry must be bin/run-arbiter-service.sh")
    if manifest.get("arguments") != ["{target}", "{session}", "{control_topic}"]:
        raise Reject("manifest arguments must be ['{target}', '{session}', '{control_topic}']")
    if manifest.get("control_topic") != f"/{name}/control_cmd":
        raise Reject("manifest control_topic mismatch")
    policies = manifest.get("entry_policies")
    if (not isinstance(policies, list) or not policies
            or not all(isinstance(item, str) and re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]{0,63}", item)
                       for item in policies)
            or len(set(policies)) != len(policies)):
        raise Reject("manifest entry_policies invalid")
    if manifest.get("default_entry_policy") not in policies:
        raise Reject("manifest default_entry_policy not in entry_policies")
    if "web_ui" in manifest and not valid_web_ui(manifest["web_ui"]):
        raise Reject("manifest web_ui invalid")
    handover = manifest.get("handover")
    if handover is not None:
        if not isinstance(handover, dict):
            raise Reject("manifest handover invalid")
        allowed = {"mode", "motion", "minimum_dof", "head_control", "max_tilt_deg",
                   "max_angular_speed", "stable_ms"}
        if set(handover) - allowed:
            raise Reject(f"manifest handover has unknown keys: {sorted(set(handover) - allowed)}")
        mode = handover.get("mode")
        if mode not in HANDOVER_MODES:
            raise Reject(f"manifest handover.mode invalid: {mode!r}")
        motion = handover.get("motion")
        if motion is not None and not (isinstance(motion, str)
                                       and mode == "Tracking"
                                       and re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]*\.npz", motion)):
            raise Reject("manifest handover.motion invalid (Tracking .npz file name only)")
        dof = handover.get("minimum_dof")
        if dof is not None and not (type(dof) is int and 0 <= dof <= 31):
            raise Reject("manifest handover.minimum_dof out of range")
        head = handover.get("head_control")
        if head is not None and head not in ("off", "on", "any"):
            raise Reject("manifest handover.head_control invalid")


def check_entry_name(name: str, relative: str, context: str) -> None:
    parts = Path(relative).parts
    if (not parts or parts[0] != name or relative.startswith("/")
            or any(part in (".", "..") for part in parts)):
        raise Reject(f"unsafe entry name: {context}:{relative}")


def check_stage_mode(mode: int, relative: str, context: str) -> None:
    if not (stat.S_ISREG(mode) or stat.S_ISDIR(mode)):
        raise Reject(f"non-regular entry (link/device/fifo): {context}:{relative}")
    if mode & 0o6000:
        raise Reject(f"setuid/setgid entry: {context}:{relative}")


def check_archive_mode(mode: int, relative: str, context: str) -> None:
    # tarfile.TarInfo.mode carries permission bits only (no S_IFMT bits).
    if mode & 0o6000:
        raise Reject(f"setuid/setgid entry: {context}:{relative}")


def inspect_stage(root: Path, name: str, machine_expected: int, leak: list[bytes],
                  leak_text: list[bytes]) -> None:
    entries = 0
    total = 0
    dirs: set[str] = set()
    files: dict[str, int] = {}
    for current, dir_names, file_names in os.walk(root):
        dir_names.sort()
        file_names.sort()
        for dir_name in dir_names:
            relative = (Path(current) / dir_name).relative_to(root).as_posix()
            mode = (Path(current) / dir_name).lstat().st_mode
            check_entry_name(name, f"{name}/{relative}", "stage")
            check_stage_mode(mode, relative, "stage")
            entries += 1
            dirs.add(relative)
        for file_name in file_names:
            path = Path(current) / file_name
            relative = path.relative_to(root).as_posix()
            info = path.lstat()
            check_entry_name(name, f"{name}/{relative}", "stage")
            check_stage_mode(info.st_mode, relative, "stage")
            if stat.S_ISLNK(info.st_mode):
                raise Reject(f"symlink in staged tree: {relative}")
            files[relative] = info.st_size
            entries += 1
            total += info.st_size
    if entries > MAX_ENTRIES:
        raise Reject(f"too many staged entries: {entries}")
    if total > MAX_TOTAL:
        raise Reject(f"staged tree exceeds 8 GiB: {total}")
    root_files = {rel for rel in files if "/" not in rel}
    expected_root_files = {"arbiter-service.yaml", "preflight.sh", "README.html"}
    if root_files != expected_root_files:
        raise Reject(f"unexpected package root files: {sorted(root_files)}")
    root_dirs = {rel for rel in dirs if "/" not in rel}
    if root_dirs - {"bin", "app"}:
        raise Reject(f"unexpected package root directories: {sorted(root_dirs)}")
    if "bin" not in root_dirs or "app" not in root_dirs:
        raise Reject("package root must contain bin/ and app/")
    for required in ("preflight.sh", "bin/run-arbiter-service.sh"):
        info = os.stat(root / required)
        if not stat.S_ISREG(info.st_mode) or not info.st_mode & 0o111:
            raise Reject(f"missing or non-executable: {required}")
    empty = [str(path) for path in root.rglob("*") if path.is_dir()
             and not any(path.iterdir())]
    if empty:
        raise Reject(f"empty directories in staged tree: {empty[:5]}")

    for relative, size in sorted(files.items()):
        path = root / relative
        head = path.open("rb").read(80)
        if head.startswith(LFS_POINTER):
            raise Reject(f"unresolved Git LFS pointer: {relative}")
        found = elf_machine_of(head)
        if found is not None and size >= 20 and found != machine_expected:
            raise Reject(f"wrong ELF architecture in {relative}: {found}, expected {machine_expected}")
        patterns = list(leak)
        if found is None:
            patterns += leak_text
        if not patterns:
            continue
        longest = max(len(pattern) for pattern in patterns)
        pending = b""
        with path.open("rb") as stream:
            while True:
                chunk = stream.read(4 * 1024 * 1024)
                if not chunk:
                    break
                window = pending + chunk
                for pattern in patterns:
                    if pattern in window:
                        raise Reject(
                            f"absolute path leak ({pattern.decode('utf-8', 'replace')}) in {relative}")
                pending = window[-(longest - 1):] if longest > 1 else b""

    manifest_path = root / "arbiter-service.yaml"
    check_manifest(name, unique_load(manifest_path.read_bytes()))


def inspect_archive(path: Path, name: str, machine_expected: int) -> None:
    import tarfile

    if path.stat().st_size > 2 * 1024 ** 3:
        raise Reject(f"compressed bundle exceeds 2 GiB: {path}")
    files: dict[str, object] = {}
    total = 0
    with tarfile.open(path, "r:gz") as archive:
        members = archive.getmembers()
        if len(members) > MAX_ENTRIES:
            raise Reject(f"too many tar entries: {path}")
        for member in members:
            entry_name = member.name.rstrip("/")
            check_entry_name(name, entry_name, "archive")
            check_archive_mode(member.mode, entry_name, "archive")
            if member.issym() or member.islnk() or not (member.isfile() or member.isdir()):
                raise Reject(f"unsafe or nonstandard tar entry: {member.name}")
            if entry_name in files:
                raise Reject(f"duplicate tar entry: {member.name}")
            files[entry_name] = member
            if member.isfile():
                total += member.size
        if total > MAX_TOTAL:
            raise Reject(f"unpacked bundle exceeds 8 GiB: {path}")
        required = {f"{name}/arbiter-service.yaml", f"{name}/preflight.sh",
                    f"{name}/README.html", f"{name}/bin/run-arbiter-service.sh"}
        if not required.issubset(files):
            raise Reject(f"bundle missing files: {sorted(required - set(files))}")
        for entry_name in required - {f"{name}/README.html", f"{name}/arbiter-service.yaml"}:
            member = files[entry_name]
            if not member.isfile() or not member.mode & 0o111:
                raise Reject(f"bundle entry not executable: {entry_name}")
        root_files = {entry_name for entry_name, member in files.items()
                      if len(Path(entry_name).parts) == 2 and member.isfile()}
        if root_files != {f"{name}/arbiter-service.yaml", f"{name}/preflight.sh",
                          f"{name}/README.html"}:
            raise Reject(f"unexpected package root files: {sorted(root_files)}")
        root_dirs = {entry_name for entry_name, member in files.items()
                     if len(Path(entry_name).parts) == 2 and member.isdir()}
        if root_dirs - {f"{name}/bin", f"{name}/app"}:
            raise Reject(f"unexpected package root directories: {sorted(root_dirs)}")
        manifest_stream = archive.extractfile(files[f"{name}/arbiter-service.yaml"])
        assert manifest_stream is not None
        check_manifest(name, unique_load(manifest_stream.read()))
        for member in members:
            if not member.isfile() or member.size < 20:
                continue
            stream = archive.extractfile(member)
            assert stream is not None
            head = stream.read(80)
            if head.startswith(LFS_POINTER):
                raise Reject(f"unresolved Git LFS pointer in package: {member.name}")
            found = elf_machine_of(head)
            if found is not None and found != machine_expected:
                raise Reject(f"wrong ELF architecture in {member.name}: {found}, "
                             f"expected {machine_expected}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group(required=True)
    modes.add_argument("--stage", type=Path, metavar="DIR",
                       help="staged package directory (containing the single top dir)")
    modes.add_argument("--archive", type=Path, metavar="FILE",
                       help="final .tar.gz to re-check like the pipeline gate")
    parser.add_argument("--name", required=True, help="service id / top directory name")
    parser.add_argument("--arch", required=True, choices=sorted(MACHINE_BY_ARCH))
    parser.add_argument("--leak", action="append", default=[],
                        help="byte pattern forbidden in ANY staged file (repeatable)")
    parser.add_argument("--leak-text", action="append", default=[],
                        help="byte pattern forbidden in non-ELF staged files (repeatable)")
    args = parser.parse_args()
    machine_expected = MACHINE_BY_ARCH[args.arch]
    mode = f"{'stage ' + str(args.stage) if args.stage else 'archive ' + str(args.archive)}"
    try:
        if args.stage:
            top = args.stage / args.name
            if not top.is_dir():
                raise Reject(f"staged tree missing single top directory: {top}")
            stray = [child.name for child in args.stage.iterdir() if child.name != args.name]
            if stray:
                raise Reject(f"stage root must contain only {args.name}, found: {stray}")
            inspect_stage(top, args.name, machine_expected,
                          [pattern.encode() for pattern in args.leak],
                          [pattern.encode() for pattern in args.leak_text])
        else:
            if not args.archive.is_file() or not args.archive.stat().st_size:
                raise Reject(f"missing or empty archive: {args.archive}")
            inspect_archive(args.archive, args.name, machine_expected)
    except Reject as error:
        print(f"inspect-package: REJECTED {mode}: {error}", file=sys.stderr)
        return 1
    except OSError as error:
        print(f"inspect-package: FAILED {mode}: {error}", file=sys.stderr)
        return 2
    print(f"inspect-package: OK {mode} (name={args.name} arch={args.arch})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
