#!/usr/bin/env python3
"""Standalone stdio/candidate check for the managed service entry (no arbiter).

Launches the fake HAL feedback (tests/arbiter/feedback_source.py publish),
starts bin/run-arbiter-service.sh --sim <session> <control topic> exactly the
way the Arbiter would (stdin/stdout pipes, stderr to an evidence log, own
process group, X2_ARBITER_PID set to this process), then drives the full stdio
lifecycle:

  prepare-takeover -> working -> ready-to-takeover generation=1
  console 'a','3' BEFORE takeover-complete must not disturb the run
  activate-source -> source-active
  takeover-complete -> business-enabled
  console 's' must produce a status line in the stderr log
  prepare-release -> working -> ready-to-release
  deactivate-source -> source-idle
  shutdown -> ready-to-exit -> exit code 0

While that runs, an rclpy node records every ControlCommand candidate on the
control topic and the captured stream is asserted against the candidate
contract: session, generation, strictly increasing sequence, 31 named joints,
finite limits, and the timestamp plateau property (a 50 Hz action republished
at 500 Hz keeps its generated_steady_ns for a run of consecutive frames).
"""

import argparse
import json
import os
from pathlib import Path
import re
import selectors
import signal
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import feedback_source as shared  # noqa: E402  (shared helpers + ConsoleClient)

NOTICE_RE = re.compile(r"^<ctrl-notice>([a-z-]+)((?: [a-z_]+=[^ <>]+)*)</ctrl-notice>$")


def parse_notice(line):
    match = NOTICE_RE.match(line)
    if not match:
        return None
    fields = {}
    for part in match.group(2).split():
        key, _, value = part.partition("=")
        fields[key] = value
    return match.group(1), fields


class Probe:
    def __init__(self, process, node, transcript):
        self.process = process
        self.node = node
        self.transcript = transcript
        self.selector = selectors.DefaultSelector()
        self.selector.register(process.stdout, selectors.EVENT_READ)
        self.pending = b""
        self.notices = []
        self.violations = []

    def _record(self, line):
        self.transcript.write(f"{time.strftime('%H:%M:%S')} {line}\n")
        self.transcript.flush()

    def _handle_line(self, line):
        if not line:
            return None
        parsed = parse_notice(line)
        if parsed is None:
            # The stdio contract allows only notice lines on stdout; anything
            # else is a protocol violation the real Arbiter would reject.
            self.violations.append(line)
            self._record(f"VIOLATION {line}")
            return None
        token, fields = parsed
        self.notices.append((time.monotonic(), token, fields))
        self._record(f"notice {token} {fields}")
        return token, fields

    def pump(self, spin_s=0.01):
        # Stdout drain only: the rclpy node is spun by the probe's dedicated
        # spinner thread (see main), never from here.
        events = self.selector.select(0.02)
        for _key, _mask in events:
            chunk = os.read(self.process.stdout.fileno(), 65536)
            if not chunk:
                raise AssertionError("service stdout closed unexpectedly")
            self.pending += chunk
            while b"\n" in self.pending:
                raw, self.pending = self.pending.split(b"\n", 1)
                self._handle_line(raw.decode("utf-8", errors="replace"))

    def alive(self):
        return self.process.poll() is None

    def send(self, line):
        self._record(f"send    {line}")
        self.process.stdin.write(f"<ctrl-notice>{line}</ctrl-notice>\n".encode())
        self.process.stdin.flush()

    def wait_notice(self, expect, timeout, expect_fields=None):
        """Wait for a notice whose token is in `expect` (a set)."""
        expect_fields = expect_fields or {}
        deadline = time.monotonic() + timeout
        index = len(self.notices)
        while time.monotonic() < deadline:
            if not self.alive():
                raise AssertionError(
                    f"service exited before {sorted(expect)}: code={self.process.returncode}")
            self.pump()
            for _stamp, token, fields in self.notices[index:]:
                if token == "error":
                    raise AssertionError(f"service reported error notice: {fields}")
                if token in expect:
                    for key, value in expect_fields.items():
                        assert fields.get(key) == value, \
                            (f"{token} field {key}={fields.get(key)!r}", f"expected {value!r}")
                    return token, fields
            index = len(self.notices)
        raise AssertionError(f"timed out after {timeout}s waiting for {sorted(expect)}; "
                             f"last notices: {self.notices[-5:]}")


def stop_process_group(process, name):
    if process is None or process.poll() is not None:
        return
    try:
        os.killpg(process.pid, signal.SIGTERM)
    except OSError:
        process.send_signal(signal.SIGTERM)
    try:
        process.wait(timeout=10)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except OSError:
            process.kill()
        process.wait(timeout=5)


def analyze_candidates(frames, session, generation, joint_names, summary):
    """Assert the candidate contract on the captured (recv_monotonic_ns, msg) list."""
    # The subscriber is best-effort python at a 500 Hz publisher: the received
    # fraction varies with host load (observed 10-80%). The drop-proof checks
    # below (receive-time span, sequence-space stamp plateaus, monotone
    # sequences) carry the contract; this floor only rejects a dead stream.
    assert len(frames) >= 150, f"only {len(frames)} candidates captured"
    span = (frames[-1][0] - frames[0][0]) / 1e9
    assert span >= 5.0, f"candidate window only {span:.2f}s"

    sequences = [message.sequence for _, message in frames]
    assert all(a < b for a, b in zip(sequences, sequences[1:])), "sequence not increasing"
    stamps = [message.generated_steady_ns for _, message in frames]
    assert all(stamp > 0 for stamp in stamps), "non-positive generated_steady_ns"
    assert all(a <= b for a, b in zip(stamps, stamps[1:])), "generated_steady_ns went backwards"

    for _, message in frames:
        assert message.session_id == session, \
            (f"candidate session {message.session_id!r} != {session!r}")
        assert message.generation == generation, \
            f"candidate generation {message.generation} != {generation}"
        assert len(message.joints) == 31, f"{len(message.joints)} joints"
        names = [joint.name for joint in message.joints]
        assert len(set(names)) == 31, "duplicate joint names"
        assert set(names) == set(joint_names), "joint names differ from the config pose set"
        for joint in message.joints:
            for field in ("position", "velocity", "effort"):
                value = getattr(joint, field)
                assert value == value and abs(value) != float("inf"), \
                    f"non-finite {field} for {joint.name}"
            assert joint.stiffness >= 0.0 and joint.damping >= 0.0, joint.name
        assert len(message.torque_limits) == 31 and len(message.position_limits) == 31, \
            "limit arrays must cover every commanded joint"
        for limit in message.torque_limits:
            assert limit.lower <= 0.0 <= limit.upper, (limit.name, limit.lower, limit.upper)
            assert limit.lower == limit.lower and limit.upper == limit.upper, "nan torque limit"
        for limit in message.position_limits:
            assert limit.lower <= limit.upper, (limit.name, limit.lower, limit.upper)
            assert limit.lower == limit.lower and limit.upper == limit.upper, "nan position limit"

    # Timestamp plateau: a 50 Hz action republished at 500 Hz keeps its stamp.
    # DDS best-effort may drop received frames, so a plateau's length is
    # measured in the publisher's own sequence space (last - first + 1), which
    # loss cannot shrink except at the capture window's first and last groups
    # (truncated by the capture itself). Nominal plateaus are ~10 frames
    # (500 Hz republish of a 50 Hz action); a publisher that restamps every
    # 500 Hz frame would show spans of 1.
    plateaus = []
    run_start = 0
    for index in range(1, len(frames) + 1):
        if index == len(frames) or stamps[index] != stamps[run_start]:
            plateaus.append((stamps[run_start], sequences[run_start],
                             sequences[index - 1], index - run_start))
            run_start = index
    from collections import Counter
    summary["plateau_span_histogram"] = dict(Counter(
        last - first + 1 for _stamp, first, last, _count in plateaus))
    summary["sequence_delta_histogram"] = dict(Counter(
        b - a for a, b in zip(sequences, sequences[1:])))
    assert len(plateaus) >= 10, f"only {len(plateaus)} stamp plateaus captured"
    spans = [last - first + 1 for _stamp, first, last, _count in plateaus]
    interior_spans = spans[1:-1] if len(spans) > 2 else spans
    # A 50 Hz action republished at 500 Hz spans ~10 sequences, but the
    # ACCEPTANCE cadence jitters (a late inference tick starts late, so two
    # acceptances can occasionally land inside one 2 ms publish period — a
    # legitimately short plateau). The failure mode to reject is a publisher
    # that restamps every frame: that shows a degenerate distribution, not a
    # low minimum. So: the typical plateau must hold several sequences, and at
    # least one plateau must show the full ~10x republish.
    median_span = sorted(interior_spans)[len(interior_spans) // 2]
    assert median_span >= 4, \
        f"median action stamp plateau only {median_span} sequences; " \
        "the 500 Hz republish is not keeping the action stamp"
    assert max(spans) >= 8, \
        f"best action stamp plateau only {max(spans)} sequences; " \
        "no full 50 Hz action period of 500 Hz republishes was observed"
    loss_free = 1
    best_loss_free = 1
    for index in range(1, len(frames)):
        if stamps[index] == stamps[index - 1] and sequences[index] == sequences[index - 1] + 1:
            loss_free += 1
            best_loss_free = max(best_loss_free, loss_free)
        else:
            loss_free = 1

    ages_ms = [(recv - stamp) / 1e6 for recv, stamp in
               ((recv, message.generated_steady_ns) for recv, message in frames)]
    assert min(ages_ms) >= -2.0, f"candidate stamped in the future by {-min(ages_ms):.1f} ms"
    assert max(ages_ms) <= 200.0, f"stale candidate: {max(ages_ms):.1f} ms old at receive"

    distinct = len(set(stamps))
    distinct_per_second = distinct / span
    # Nominal is 15-30 distinct action stamps per second on the adapter's own
    # tick acceptance; the hard sanity band below only rejects the failure
    # modes (one stamp forever, or a fresh stamp per 500 Hz frame).
    assert 5.0 <= distinct_per_second <= 80.0, \
        f"distinct stamps per second {distinct_per_second:.1f} outside sanity band"

    summary["candidate_window_s"] = round(span, 3)
    summary["candidate_count"] = len(frames)
    summary["distinct_stamps"] = distinct
    summary["distinct_stamps_per_second"] = round(distinct_per_second, 2)
    summary["max_loss_free_plateau"] = best_loss_free
    summary["median_plateau_span_sequences"] = median_span
    summary["plateau_count"] = len(plateaus)
    summary["max_age_ms"] = round(max(ages_ms), 1)
    summary["sequence_first_last"] = [sequences[0], sequences[-1]]
    return summary


def wait_for_line_after(path, pattern, before_text, timeout):
    """Wait until `pattern` appears in the appended tail of `path`."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        text = path.read_text(errors="replace")
        tail = text[len(before_text):] if text.startswith(before_text[:1024]) else text
        match = re.search(pattern, tail)
        if match:
            return text, match
        time.sleep(0.2)
    text = path.read_text(errors="replace")
    return text, re.search(pattern, text[len(before_text):] if before_text else text)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--package-root", type=Path, required=True)
    parser.add_argument("--source-config", type=Path, required=True)
    parser.add_argument("--report-dir", type=Path, required=True)
    parser.add_argument("--evidence-dir", type=Path, required=True)
    parser.add_argument("--log-dir", type=Path, required=True)
    parser.add_argument("--results-file", type=Path, required=True)
    args = parser.parse_args()
    for directory in (args.report_dir, args.evidence_dir, args.log_dir):
        directory.mkdir(parents=True, exist_ok=True)

    evidence = args.evidence_dir
    result = {"id": "stdio_candidate", "status": "failed",
              "evidence": ["evidence/stdio_candidate-summary.json"]}
    summary = {"phase": "startup"}
    evidence_names = ["stdio_candidate-summary.json", "stdio_candidate-notices.log",
                      "stdio_candidate-console.log", "stdio_candidate-service-stderr.log",
                      "stdio_candidate-candidates.json"]
    result["evidence"] = [f"evidence/{name}" for name in evidence_names]
    summary_path = evidence / "stdio_candidate-summary.json"

    def finish(status, exit_code):
        summary["status"] = status
        summary_path.write_text(json.dumps(summary, indent=1, default=str) + "\n")
        result["status"] = status
        args.results_file.parent.mkdir(parents=True, exist_ok=True)
        args.results_file.write_text(json.dumps(result, indent=1) + "\n")
        return exit_code

    manifest = shared.load_manifest_file(args.package_root / "arbiter-service.yaml")
    name = manifest["name"]
    control_topic = manifest["control_topic"]
    entry_policy = manifest["default_entry_policy"]
    summary["manifest"] = {key: manifest.get(key) for key in
                           ("name", "control_topic", "entry_policies",
                            "default_entry_policy", "handover")}
    wrapper = args.package_root / manifest["entry"]
    if not wrapper.is_file() or not os.access(wrapper, os.X_OK):
        summary["error"] = f"entry not executable: {wrapper}"
        return finish("failed", 1)

    import secrets
    domain = secrets.randbelow(130) + 100
    os.environ["ROS_DOMAIN_ID"] = str(domain)
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ.pop("CYCLONEDDS_URI", None)
    summary["ros_domain_id"] = domain
    session = f"stdio-probe-{os.getpid()}"
    summary["session"] = session

    feedback = None
    service = None
    node = None
    stderr_file = None
    stderr_path = evidence / "stdio_candidate-service-stderr.log"
    try:
        import rclpy
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
        from x2_module_interfaces.msg import ControlCommand

        # ---- fake HAL feedback ------------------------------------------------
        feedback_log = (args.log_dir / "stdio_candidate-feedback.log").open("w")
        feedback = subprocess.Popen(
            [sys.executable, str(HERE / "feedback_source.py"), "publish",
             "--config", str(args.source_config), "--duration", "900",
             "--log", str(args.log_dir / "stdio_candidate-feedback-stats.log")],
            stdout=subprocess.PIPE, stderr=feedback_log, text=True, start_new_session=True)
        ready_line = feedback.stdout.readline()
        ready = json.loads(ready_line) if ready_line.startswith("{") else {}
        assert ready.get("FEEDBACK_READY"), f"feedback source not ready: {ready_line!r}"
        summary["feedback_ready"] = ready

        rclpy.init()
        node = rclpy.create_node("x2_adapter_test_stdio_probe")
        candidate_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=64,
                                   reliability=ReliabilityPolicy.BEST_EFFORT)
        frames = []
        node.create_subscription(
            ControlCommand, control_topic,
            lambda msg: frames.append((time.monotonic_ns(), msg)), candidate_qos)
        # A DEDICATED spinner thread collects candidates continuously. Spinning
        # on the main thread between stdout waits starves the subscription to
        # ~1 frame per action period, which collapses every stamp plateau to a
        # single received frame and defeats the sequence-space measurement.
        import threading
        spinner_stop = threading.Event()
        def spin_node():
            while not spinner_stop.is_set() and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.05)
        spinner = threading.Thread(target=spin_node, daemon=True)
        spinner.start()
        # Wait for the service subscription to appear (1 subscriber expected).
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            time.sleep(0.1)
            if node.count_subscribers(control_topic) >= 1:
                break

        # ---- managed entry ----------------------------------------------------
        # INTEGRATION: wrapper contract = bin/run-arbiter-service.sh with the
        # three Arbiter arguments --sim/--real, session, control topic; it sets
        # up its own environment and cds to its app directory itself.
        env = os.environ.copy()
        env["X2_ARBITER_PID"] = str(os.getpid())
        stderr_file = stderr_path.open("w")
        service = subprocess.Popen(
            [str(wrapper), "--sim", session, control_topic],
            cwd=str(args.package_root), env=env, stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, stderr=stderr_file, start_new_session=True)
        summary["service_pid"] = service.pid

        with (evidence / "stdio_candidate-notices.log").open("w") as transcript, \
                (evidence / "stdio_candidate-console.log").open("w") as console_transcript:
            probe = Probe(service, node, transcript)

            # ---- prepare -----------------------------------------------------
            summary["phase"] = "prepare-takeover"
            probe.send(f"prepare-takeover entry_policy={entry_policy}")
            probe.wait_notice({"working"}, 120)
            probe.wait_notice({"ready-to-takeover"}, 120,
                              expect_fields={"generation": "1",
                                             "entry_policy": entry_policy})
            mark = len(probe.notices)
            plateau_note = f"candidates captured while preparing: {len(frames)}"
            transcript.write(plateau_note + "\n")

            # ---- console surface before business ------------------------------
            console = shared.ConsoleClient(console_transcript)
            console.connect(args.package_root / "app" / "console.sock")
            stderr_before = stderr_path.read_text(errors="replace")
            console.send_key("a")
            console.send_key("3")
            time.sleep(1.5)
            assert probe.alive(), "service died after console 'a'+'3' before takeover-complete"
            extra = probe.notices[mark:]
            assert not [n for n in extra if n[1] == "error"], f"error notice after 'a'+'3': {extra}"
            grown = stderr_path.read_text(errors="replace")[len(stderr_before):]
            assert "tennis policy engaged" not in grown, \
                "business state changed through the console before takeover-complete"

            # ---- activate ------------------------------------------------------
            summary["phase"] = "activate"
            probe.send("activate-source generation=1")
            probe.wait_notice({"source-active"}, 60, expect_fields={"generation": "1"})
            probe.send("takeover-complete generation=1")
            probe.wait_notice({"business-enabled"}, 60, expect_fields={"generation": "1"})

            # ---- console status after business --------------------------------
            status_before = stderr_path.read_text(errors="replace")
            console.send_key("s")
            time.sleep(1.5)
            console.close()
            _text, match = wait_for_line_after(
                stderr_path, r"status: mode=", status_before, 5.0)
            assert match is not None, "no status line after console 's'"
            summary["status_line_after_s"] = True

            # ---- candidate window ---------------------------------------------
            summary["phase"] = "candidates"
            started = time.monotonic()
            first = len(frames)
            # Collect ~6 s so the receive-time span clears the 5 s assertion
            # with margin (a 5.0 s loop reliably measures 4.9x s).
            while time.monotonic() - started < 6.0:
                probe.pump(0.02)
            # Only frames captured AFTER business-enabled: the earlier prepare
            # phase legitimately emits damping frames whose stamp is their own
            # compose time (they are recomputed from measured state each cycle,
            # not republished policy actions), which would fail the action
            # plateau assertion by design.
            window = frames[first:]
            analyze_candidates(window, session, 1,
                               list(shared.read_pose_block(args.source_config)), summary)
            assert node.count_publishers(control_topic) == 1, \
                "exactly one candidate publisher (the service) is expected"
            summary["console_pre_business_no_state_change"] = True

            # ---- release ------------------------------------------------------
            summary["phase"] = "prepare-release"
            probe.send("prepare-release")
            probe.wait_notice({"working"}, 60)
            probe.wait_notice({"ready-to-release"}, 90, expect_fields={"generation": "1"})
            probe.send("deactivate-source generation=1")
            probe.wait_notice({"source-idle"}, 60, expect_fields={"generation": "1"})

            # ---- rapid prepare/deactivate: no post-idle old-generation frame --
            # Gate closure and the 500 Hz publish must be linearizable: after a
            # source-idle confirmation for generation G, no candidate of
            # generation <= G may appear on the wire again. Hammer short
            # cycles (prepare -> ready -> activate -> release -> deactivate)
            # so an in-flight publish racing EndOutput would be exposed.
            summary["phase"] = "rapid_cycles"
            source_idle_marks = [t for t, token, _ in probe.notices
                                 if token == "source-idle"]
            for cycle in range(2, 7):
                gen = str(cycle)
                probe.send(f"prepare-takeover entry_policy={entry_policy}")
                probe.wait_notice({"ready-to-takeover"}, 120,
                                  expect_fields={"generation": gen,
                                                 "entry_policy": entry_policy})
                probe.send(f"activate-source generation={gen}")
                probe.wait_notice({"source-active"}, 60,
                                  expect_fields={"generation": gen})
                probe.send(f"takeover-complete generation={gen}")
                probe.wait_notice({"business-enabled"}, 60,
                                  expect_fields={"generation": gen})
                probe.send("prepare-release")
                probe.wait_notice({"ready-to-release"}, 90,
                                  expect_fields={"generation": gen})
                probe.send(f"deactivate-source generation={gen}")
                probe.wait_notice({"source-idle"}, 60,
                                  expect_fields={"generation": gen})
                source_idle_marks.append(probe.notices[-1][0])
                # Everything received from here on must be strictly newer in
                # generation than the one just closed.
                mark_index = len(frames)
                time.sleep(0.35)
                late = [msg for _, msg in frames[mark_index:]
                        if msg.generation <= cycle]
                assert not late, \
                    f"old-generation candidate after source-idle of generation {gen}"
            summary["rapid_cycles"] = 5
            # Re-verify the invariant for the frames received DURING the
            # hammering, against each source-idle confirmation time. The mark
            # of the Nth source-idle closed generation N: any frame of
            # generation <= N arriving later is an old-generation leak; frames
            # of newer generations are the next cycle's legitimate output.
            for mark_s in source_idle_marks:
                mark_ns = int(mark_s * 1e9)
                gen_at_mark = sum(1 for t, token, _ in probe.notices
                                  if token == "source-idle" and t <= mark_s)
                # 150 ms reception grace: the service-side linearization is
                # publish-before-idle-write, but a frame written just before
                # the idle notice can be DELIVERED after the probe reads the
                # notice (best-effort transport skew) without being a leak.
                late = [msg for recv_ns, msg in frames
                        if recv_ns > mark_ns + 150_000_000
                        and msg.generation <= gen_at_mark]
                assert not late, \
                    f"candidate of generation <= {gen_at_mark} published after " \
                    f"its source-idle ({len(late)} frames)"

            # ---- SIGTERM: publication halts, cleanup, clean exit ---------------
            summary["phase"] = "sigterm"
            probe.send(f"prepare-takeover entry_policy={entry_policy}")
            probe.wait_notice({"ready-to-takeover"}, 120,
                              expect_fields={"generation": "7",
                                             "entry_policy": entry_policy})
            probe.send("activate-source generation=7")
            probe.wait_notice({"source-active"}, 60, expect_fields={"generation": "7"})
            mark_index = len(frames)
            time.sleep(1.0)
            baseline = len(frames) - mark_index
            assert baseline > 50, f"only {baseline} candidates before signal"
            t_signal = time.monotonic_ns()
            os.killpg(probe.process.pid, signal.SIGTERM)
            # Keep collecting: after the in-flight frame completes, ZERO new
            # candidates may arrive (transport grace 150 ms), and the process
            # must run its cleanup and exit 0 with the socket removed. Reading
            # EOF on stdout is EXPECTED here — it closes when the service
            # exits — so the pump's EOF assertion is suppressed in this phase.
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline:
                try:
                    probe.pump(0.05)
                except AssertionError:
                    pass
                if probe.process.poll() is not None:
                    break
            settle_deadline = time.monotonic() + 2.0
            while time.monotonic() < settle_deadline:
                time.sleep(0.05)
            code = probe.process.wait(timeout=30)
            assert code == 0, f"service exited with code {code} after SIGTERM"
            after = [(recv_ns, msg) for recv_ns, msg in frames
                     if recv_ns > t_signal + 150_000_000]
            summary["sigterm"] = {
                "frames_before_signal": baseline,
                "frames_after_signal_grace": len(after),
                "exit_code": code,
            }
            assert not after, \
                f"{len(after)} candidates after SIGTERM (grace 150 ms)"
            assert not (args.package_root / "app" / "console.sock").exists(), \
                "console socket not removed after SIGTERM"
            summary["service_exit_code"] = code
        if probe.violations:
            raise AssertionError(f"non-notice stdout lines: {probe.violations[:5]}")
        summary["notices"] = [{"t": round(t, 3), "token": token, "fields": fields}
                              for t, token, fields in probe.notices]
        summary["candidates_total"] = len(frames)

        (evidence / "stdio_candidate-candidates.json").write_text(json.dumps({
            "count": len(frames),
            "session": session,
            "generation": 1,
            "first_sequence": frames[0][1].sequence if frames else None,
            "last_sequence": frames[-1][1].sequence if frames else None,
            "stats": summary, "feedback_ready": ready}, indent=1, default=str) + "\n")
        return finish("passed", 0)
    except Exception as error:
        import traceback
        summary["error"] = f"{type(error).__name__}: {error}"
        summary["traceback"] = traceback.format_exc()[-4000:]
        (evidence / "stdio_candidate-candidates.json").write_text(json.dumps({
            "count": len(locals().get("frames", [])), "stats": summary},
            indent=1, default=str) + "\n")
        print(summary["error"], file=sys.stderr)
        return finish("failed", 1)
    finally:
        stop_process_group(service, "service")
        stop_process_group(feedback, "feedback")
        if stderr_file is not None:
            try:
                stderr_file.close()
            except OSError:
                pass
        # Stop and JOIN the spinner before tearing rclpy down: destroying the
        # context under a spinning thread terminates the interpreter (the C++
        # layer raises in the thread), which would turn a passing run into a
        # signal-grade exit code.
        try:
            spinner_stop.set()
            spinner.join(timeout=5)
        except Exception:
            pass
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        try:
            import rclpy
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    sys.exit(main())
