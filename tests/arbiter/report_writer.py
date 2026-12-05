#!/usr/bin/env python3
"""Assemble the adapter test report (and small run-manifest lines).

Modes:

  add       record one check result as <results-dir>/<id>.json
  write     merge every result into the final report and verify the evidence
  manifest  append one json line to the run manifest

Report schema (docs/agent-service-integration/spec.html section 5 and
automation/service_adapter/pipeline.py check_report):

  {"schema_version": 1,
   "target": "sim",
   "status": "passed" | "failed",
   "checks": [{"id": "...", "status": "passed", "evidence": ["evidence/..."]}, ...]}

Evidence rules enforced here mirror the pipeline gate: the eight fixed check
ids exactly, at least one evidence file per check, paths relative to the report
directory (or /output-prefixed, normalized to relative), globally unique, no
empty strings, and each an existing, non-symlink, nonempty regular file with an
mtime not older than the test start. A check whose evidence fails verification
is demoted to failed.
"""

import argparse
import json
import os
from pathlib import Path
import sys
import time

CHECK_IDS = ("native_regression", "stdio_candidate", "handover", "business",
             "return", "preempt", "single_hal", "dependency_cleanup")


class ReportError(RuntimeError):
    pass


def normalize_evidence(report_dir, item):
    if not isinstance(item, str) or not item.strip():
        raise ReportError(f"empty evidence path: {item!r}")
    item = item.strip()
    if "\n" in item or "\0" in item:
        raise ReportError(f"invalid evidence path: {item!r}")
    path = Path(item)
    candidate = path if path.is_absolute() else report_dir / path
    try:
        candidate = candidate.resolve()
        relative = candidate.relative_to(report_dir)
    except (ValueError, OSError) as error:
        raise ReportError(f"evidence path leaves the report directory: {item}") from error
    if relative.parts and ".." in relative.parts:
        raise ReportError(f"evidence path escapes the report directory: {item}")
    return candidate, str(relative)


def verify_evidence_file(path, since_ns, report_root):
    if path.is_symlink():
        return "symlink"
    relative = None
    try:
        relative = path.relative_to(report_root)
    except ValueError:
        return "outside report directory"
    for depth in range(1, len(relative.parts)):
        if (report_root / Path(*relative.parts[:depth])).is_symlink():
            return f"symlinked parent at {Path(*relative.parts[:depth])}"
    if not path.is_file():
        return "not a regular file"
    if path.stat().st_size == 0:
        return "empty file"
    if path.stat().st_mtime_ns < since_ns:
        return f"stale mtime {path.stat().st_mtime_ns} < start {since_ns}"
    return None


def cmd_add(args):
    if args.id not in CHECK_IDS:
        raise ReportError(f"unknown check id {args.id!r}; allowed: {CHECK_IDS}")
    if args.status not in ("passed", "failed"):
        raise ReportError(f"status must be passed|failed, got {args.status!r}")
    if not args.evidence:
        raise ReportError("at least one evidence path is required")
    seen = set()
    evidence = []
    for item in args.evidence:
        if not item or not item.strip():
            raise ReportError(f"empty evidence path: {item!r}")
        if item in seen:
            raise ReportError(f"duplicate evidence path in one check: {item}")
        seen.add(item)
        evidence.append(item)
    args.results_dir.mkdir(parents=True, exist_ok=True)
    entry = {"id": args.id, "status": args.status, "evidence": evidence}
    (args.results_dir / f"{args.id}.json").write_text(json.dumps(entry, indent=1) + "\n")
    return 0


def cmd_write(args):
    report_dir = args.report.parent.resolve()
    if args.report.is_symlink():
        raise ReportError(f"report path is a symlink: {args.report}")
    if not args.results_dir.is_dir():
        raise ReportError(f"missing results directory: {args.results_dir}")
    results = {}
    for path in sorted(args.results_dir.glob("*.json")):
        try:
            entry = json.loads(path.read_text())
        except (OSError, json.JSONDecodeError) as error:
            raise ReportError(f"unreadable result {path}: {error}") from error
        check_id = entry.get("id") if isinstance(entry, dict) else path.stem
        if check_id in results:
            raise ReportError(f"duplicate result for {check_id}")
        results[check_id] = entry
    missing = [check_id for check_id in CHECK_IDS if check_id not in results]
    if missing:
        raise ReportError(f"missing check results: {missing}")
    extra = [check_id for check_id in results if check_id not in CHECK_IDS]
    if extra:
        raise ReportError(f"unexpected check ids: {sorted(extra)}")

    used = {}
    checks = []
    overall = "passed"
    notes = []
    for check_id in CHECK_IDS:
        entry = results[check_id]
        status = entry.get("status")
        if status not in ("passed", "failed"):
            status = "failed"
            notes.append(f"{check_id}: invalid status demoted to failed")
        evidence = []
        for item in entry.get("evidence", []):
            try:
                absolute, relative = normalize_evidence(report_dir, item)
            except ReportError as error:
                status = "failed"
                notes.append(f"{check_id}: {error}")
                continue
            if str(absolute) in used:
                status = "failed"
                notes.append(f"{check_id}: evidence reused: {relative}")
                continue
            problem = verify_evidence_file(absolute, args.start_ns, report_dir)
            if problem:
                status = "failed"
                notes.append(f"{check_id}: evidence {relative}: {problem}")
                continue
            used[str(absolute)] = check_id
            evidence.append(relative)
        if not evidence:
            status = "failed"
            notes.append(f"{check_id}: no valid evidence")
        if status != "passed":
            overall = "failed"
        checks.append({"id": check_id, "status": status, "evidence": evidence})

    report = {"schema_version": 1, "target": "sim", "status": overall,
              "checks": checks, "generated_at": time.strftime("%Y-%m-%dT%H:%M:%SZ",
                                                              time.gmtime())}
    if notes:
        report["notes"] = notes
    args.report.parent.mkdir(parents=True, exist_ok=True)
    temporary = args.report.with_suffix(args.report.suffix + ".tmp")
    temporary.write_text(json.dumps(report, indent=1) + "\n")
    os.replace(temporary, args.report)
    print(f"report {overall}: {args.report}")
    for note in notes:
        print(f"  note: {note}", file=sys.stderr)
    return 0 if overall == "passed" else 1


def cmd_manifest(args):
    args.file.parent.mkdir(parents=True, exist_ok=True)
    entry = {"step": args.step, "command": args.command, "pid": args.pid,
             "seconds": args.seconds, "wall": time.strftime("%Y-%m-%dT%H:%M:%SZ",
                                                            time.gmtime())}
    with args.file.open("a") as stream:
        stream.write(json.dumps(entry) + "\n")
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="mode", required=True)

    adder = sub.add_parser("add", help="record one check result")
    adder.add_argument("--results-dir", type=Path, required=True)
    adder.add_argument("--id", required=True)
    adder.add_argument("--status", required=True)
    adder.add_argument("--evidence", action="append", default=[])
    adder.set_defaults(func=cmd_add)

    writer = sub.add_parser("write", help="merge and verify the final report")
    writer.add_argument("--report", type=Path, required=True)
    writer.add_argument("--results-dir", type=Path, required=True)
    writer.add_argument("--start-ns", type=int, default=0)
    writer.set_defaults(func=cmd_write)

    manifest = sub.add_parser("manifest", help="append a run-manifest line")
    manifest.add_argument("--file", type=Path, required=True)
    manifest.add_argument("--step", required=True)
    manifest.add_argument("--command", required=True)
    manifest.add_argument("--pid", default=None)
    manifest.add_argument("--seconds", default=None)
    manifest.set_defaults(func=cmd_manifest)

    args = parser.parse_args()
    try:
        return args.func(args)
    except ReportError as error:
        print(f"report_writer error: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
