# x2_docker documentation index

This page is the entry point for the documents in `docs/`. It is a map, not a status board: every
plan states its own status in its header, and the cross-repository state of the work lives in
`/home/agiuser/projects/research/NOW.md`. When this index and a document disagree, the document
wins and this index is wrong.

## Where to look first

| You want | Read |
|---|---|
| to continue the controller work: what remains and how to run a simulation | [`HANDOVER-2026-12-04.md`](HANDOVER-2026-12-04.md) |
| how to build the deployment package and its build image | [`build/README.md`](build/README.md) |
| the fixed meaning of a controller tick | [`glossary.md`](glossary.md) |
| to run the simulator and the controller | [`../README.md`](../README.md) (quick start, workflow, bundle families) |
| the D5 lane end to end (removed; history) | [`plan/PLAN-diffusion-d5-controller.md`](plan/PLAN-diffusion-d5-controller.md) |
| the frozen D5 dimensions and interfaces | [`plan/D5_SIM_INTERFACES.md`](plan/D5_SIM_INTERFACES.md) |
| the flow (Euler x0) lane (removed; history) | [`plan/PLAN-d5-flow-matching-sampler.md`](plan/PLAN-d5-flow-matching-sampler.md), [`plan/PLAN-flow-dedicated-runner.md`](plan/PLAN-flow-dedicated-runner.md) |
| the guided `a+8` engagement (removed; history) | [`plan/PLAN-diffusion-keyframe-guidance.md`](plan/PLAN-diffusion-keyframe-guidance.md), [`plan/flow-guidance-references.md`](plan/flow-guidance-references.md) |
| to run the controller with the motion-capture ball source, to read the per-second ball evidence, or to see why there is no estimate | [`operator/RUN-MOCAP-BALL-SOURCE.md`](operator/RUN-MOCAP-BALL-SOURCE.md) |
| to run a tennis simulation at all, or to change what the simulated ball measurement looks like (rate, latency, stalls, noise) | [`../README.md`](../README.md) step 1, and [`../tools/tennis_shadow/README.md`](../tools/tennis_shadow/README.md) — parameters live in [`../tools/tennis_shadow/publisher.json`](../tools/tennis_shadow/publisher.json) |
| to A/B the tennis simulation's three ball-history slots (latest-three against a fixed 60/120 ms spaced selection), with the exact baseline and spaced launch commands | [`operator/RUN-TENNIS-MOCAP-HISTORY-AB.md`](operator/RUN-TENNIS-MOCAP-HISTORY-AB.md) |
| to make the tennis ball source selectable — OptiTrack motion capture or head stereo — and where the measured frame transform and latency are read from config | [`plan/PLAN-ball-source-mocap.md`](plan/PLAN-ball-source-mocap.md) |
| to refine three mocap-to-pelvis parameters from a floor sweep at one fixed robot posture | [`reports/REPORT-mocap-pelvis-floor-fit.md`](reports/REPORT-mocap-pelvis-floor-fit.md) |
| which tennis arm to try next on `.162`, and why the jammed lineage is the one to keep — the ring rule, the free-waist risk, the 30 Hz cost, and the full 2026-12-03 arm ledger | [`reports/FINDINGS-tennis-arm-selection-20261203.md`](reports/FINDINGS-tennis-arm-selection-20261203.md) |
| to see how far the training simulator's joint servo is from the measured robot servo across 24 joints, and which model parameter explains it | [`reports/REPORT-sim-vs-robot-servo.md`](reports/REPORT-sim-vs-robot-servo.md) |
| to check the `.162` and `.234` step-recorder delay, the quiet late knee holds and the hip-roll overshoot; hardware latency is unmeasured | [measurement report](reports/REPORT-joint-step-162-20261121.md) · [recorder repair plan and offline acceptance gates](plan/PLAN-joint-step-recorder-v2.md) |
| the per-joint rise time of all 31 joints on `.162`, and why it is not a transport delay | [all-joint 3 deg report](reports/REPORT-joint-latency-162-20261124.md) |
| to continue the mocap-to-pelvis calibration in a fresh session: background, the tools that already exist, the traps that produced false numbers, and the ordered next actions | [`operator/HANDOVER-MOCAP-PELVIS-FIT.md`](operator/HANDOVER-MOCAP-PELVIS-FIT.md) |
| to tune the motion-capture system itself — the chain, the rigid bodies, the measured rate and latency, the data-quality tests, the failure modes, the available knobs, and what is still unknown | [`operator/HANDOVER-MOCAP-SYSTEM-20261201.md`](operator/HANDOVER-MOCAP-SYSTEM-20261201.md) |
| to plan a six-parameter mocap-to-pelvis fit from one floor and several pelvis tilts, without tape measurements | [`plan/PLAN-mocap-pelvis-multipose-floor-fit.md`](plan/PLAN-mocap-pelvis-multipose-floor-fit.md) |
| to continue the 112-wide / 29-action tennis controller work in a fresh session, or to see what is done, what is untested, and the ordered follow-ups | [`operator/HANDOVER-112-WIDE-CONTROLLER.md`](operator/HANDOVER-112-WIDE-CONTROLLER.md) |
| to replay one recorded run in 3D with pause, scrub, step forward and step backward, or to build that player | [`operator/REPLAY-VIEWER.md`](operator/REPLAY-VIEWER.md) — how to run it — and the survey in [`operator/HANDOVER-REPLAY-VIEWER.md`](operator/HANDOVER-REPLAY-VIEWER.md) |
| to diagnose a safety latch | [`operator/SENSOR-WATCHDOG-DIAGNOSTICS.md`](operator/SENSOR-WATCHDOG-DIAGNOSTICS.md), [`operator/RECEIVE-STALL-DEBUG.md`](operator/RECEIVE-STALL-DEBUG.md), and the 2026-10-28 stall handover [`operator/HANDOVER-SENSOR-STALE-EXECUTOR-STALL.md`](operator/HANDOVER-SENSOR-STALE-EXECUTOR-STALL.md) |
| to calibrate the tennis stereo pair (chessboard), or to measure the camera-to-pelvis mount | [`ESS/x2/docs/operator/TENNIS-CAMERA-CALIBRATION.md`](../../ESS/x2/docs/operator/TENNIS-CAMERA-CALIBRATION.md), and the run-it-in-a-fresh-session entry point [`TENNIS-CAMERA-CALIBRATION-HANDOVER.md`](../../ESS/x2/docs/operator/TENNIS-CAMERA-CALIBRATION-HANDOVER.md) — in the ESS repository |
| to start the tennis perception stack, or to read what it publishes and in which frame | [`TENNIS-PERCEPTION-INTERFACE.md`](../../ESS/x2/docs/operator/TENNIS-PERCEPTION-INTERFACE.md) — in the ESS repository |
| why ESS depth on robot `.132` is wrong, and the registration fix | [`REPORT-132-stereo-registration.md`](../../ESS/x2/docs/reports/REPORT-132-stereo-registration.md) — in the ESS repository |
| how long each stage of the ball pipeline takes, what the adapter change saved, and why the frame cannot be cropped before decode | [`REPORT-132-ball-pipeline-latency.md`](../../ESS/x2/docs/reports/REPORT-132-ball-pipeline-latency.md) — in the ESS repository |
| to continue the ball pipeline work in a fresh session, or to see what is already ruled out | [`HANDOVER-132-BALL-PIPELINE.md`](../../ESS/x2/docs/operator/HANDOVER-132-BALL-PIPELINE.md) — in the ESS repository |
| the ball-measurement benchmark dataset, recorder, scoring harness, and local runner | [`../../ESS/x2/bench/README.md`](../../ESS/x2/bench/README.md) — moved to the ESS repository on 2026-11-03 |
| why the head stereo on robot `.236` publishes nothing, and possible recovery routes | [original investigation](../../ESS/x2/docs/reports/REPORT-236-head-stereo-missing.md); [driver review and corrected conclusions](../../ESS/x2/docs/reports/REPORT-236-head-stereo-recovery-review.md); [comparison with `.132`](../../ESS/x2/docs/reports/REPORT-236-vs-132-camera-comparison.md) — in the ESS repository |
| the current state of the workstream | [`../../research/NOW.md`](../../research/NOW.md) |

## The folders, and the glossary

| Folder | Content | Written as |
|---|---|---|
| `operator/` | Procedures an operator runs at the keyboard or in a shell | imperative how-to, with the commands and the meaning of each printed field |
| `plan/` | Designs, implementation plans and frozen interface notes | a dated plan with an explicit `Status:` line; some are contracts (`D5_SIM_*`) |
| `reports/` | Investigation findings | a dated report with reproduced evidence and stated limits |
| `glossary.md` (a file, not a folder) | The one word every document here relies on: tick | a fixed definition, changed only with the operator |
| `HANDOVER-2026-12-04.md` (a file, not a folder) | State, remaining work and the verified simulation runbook | a dated handover, replaced by the next one |

Evidence that is tied to one run does not live here. It lives under `orchestration/` (dated
acceptance and handoff records) and `logs/diagnostics/` (per-investigation artifacts).

## D5 diffusion and flow lane

| Document | What it records | Its own dateline / status |
|---|---|---|
| [`PLAN-diffusion-d5-controller.md`](plan/PLAN-diffusion-d5-controller.md) | Adapting the tested mjlab D5 controller to X2: the original end-to-end lane plan | 2026-10-08; simulation-only software implemented 2026-10-09 |
| [`D5_SIM_INTERFACES.md`](plan/D5_SIM_INTERFACES.md) | Frozen P0 API shared by the four D5 component writers; declarations only | frozen, base `eee71d8` |
| [`D5_SIM_INTEGRATION.md`](plan/D5_SIM_INTEGRATION.md) | Historical integration record and schema notes | historical; its `a+8` mapping is superseded |
| [`PLAN-diffusion-keyframe-guidance.md`](plan/PLAN-diffusion-keyframe-guidance.md) | Reference keyframe inpainting: the guided `a+8` engagement | implemented 2026-10-11 |
| [`PLAN-keyframe-pose-overlay.md`](plan/PLAN-keyframe-pose-overlay.md) | Keyframe pose overlay on the executed row | NOT IMPLEMENTED, paused 2026-10-17 |
| [`PLAN-d5-flow-matching-sampler.md`](plan/PLAN-d5-flow-matching-sampler.md) | The Euler x0 sampler lane: grid, step count, dispatch | implemented and accepted in software 2026-10-16 |
| [`PLAN-flow-dedicated-runner.md`](plan/PLAN-flow-dedicated-runner.md) | The flow family's own runner and backend behind the `PolicyRunner` seam | approved 2026-10-17 |
| [`flow-guidance-references.md`](plan/flow-guidance-references.md) | Flow bundles carrying `guidance_references`; the guided-flow endpoint | bundle support done; the latch cause was found and fixed 2026-10-21, so its `Open` section is stale |
| [`PLAN-d5-plan-chaining.md`](plan/PLAN-d5-plan-chaining.md) | Plan chaining with a frozen root frame | T1-T3 implemented 2026-10-15 |
| [`PLAN-d5-history-injection.md`](plan/PLAN-d5-history-injection.md) | Encoding the reference motion into the eight past rows | proposed 2026-10-14, not implemented |
| [`PLAN-d5-current-row-reference.md`](plan/PLAN-d5-current-row-reference.md) | Sourcing the current row from the reference motion | plan, not implemented |
| [`PLAN-obs-replay-latent-comparison.md`](plan/PLAN-obs-replay-latent-comparison.md) | Offline observation replay and diffusion-versus-encoder latent comparison | design 2026-10-20, not validated |

## Controller structure, ownership and timing

| Document | What it records | Its own dateline / status |
|---|---|---|
| [`PLAN-runner-ownership-seam.md`](plan/PLAN-runner-ownership-seam.md) | The G0 runner, observation adapter, manager and ownership seam | implemented as an offline seam; G0 only |
| [`G6-SYNCHRONOUS-PLAN.md`](plan/G6-SYNCHRONOUS-PLAN.md) | One 50 Hz manager loop with synchronous handover | implementation authorized 2026-10-10, acceptance pending |
| [`PLAN-controller-compaction.md`](plan/PLAN-controller-compaction.md) | Source size and structure cleanup of the controller | complete for R1-R9, 2026-10-17 |
| [`PLAN-replay-controller.md`](plan/PLAN-replay-controller.md) | Recorded-command replay tool; see `analysis/replay_controller/` | implemented 2026-10-07 |

## Root-state estimator

| Document | What it records | Its own dateline / status |
|---|---|---|
| [`PLAN-hardware-root-state-integration.md`](plan/PLAN-hardware-root-state-integration.md) | Hardware root state into the controller, stages A-C | software accepted 2026-10-12 |
| [`ROOT-STATE-ESTIMATOR-DESIGN-NOTES-20261011.md`](plan/ROOT-STATE-ESTIMATOR-DESIGN-NOTES-20261011.md) | What the D5 controller consumes, and which estimator design the evidence supports | design notes 2026-10-11, nothing implemented |
| [`ROOT-STATE-ACCEPTANCE-REPAIRS-20261012.md`](plan/ROOT-STATE-ACCEPTANCE-REPAIRS-20261012.md) | Acceptance repairs after the root-state integration | 2026-10-12 |
| [`ROOT-STATE-FINAL-PREPARATION-REPAIR-20261012.md`](plan/ROOT-STATE-FINAL-PREPARATION-REPAIR-20261012.md) | Final preparation repair before acceptance | 2026-10-12 |
| [`ROOT-STATE-REMAINING-WORK-20261012.md`](plan/ROOT-STATE-REMAINING-WORK-20261012.md) | Remaining work for the estimator integration | 2026-10-12 |

## VAE tracking and tracking-mode options

| Document | What it records | Its own dateline / status |
|---|---|---|
| [`PLAN-vae-tracking.md`](plan/PLAN-vae-tracking.md) | Deploying the mjlab VAE tracker in the shared controller | proposal for review |
| [`PLAN-vae-member-menu.md`](plan/PLAN-vae-member-menu.md) | Operator-selected reference motion for `a+4` and `a+6` | implementation plan; design settled, no hardware activation |
| [`PLAN-pelvis-anchor.md`](plan/PLAN-pelvis-anchor.md) | Automatic per-policy tracking anchor selection | design record 2026-09-24; its observation path is superseded |
| [`PLAN-torso-imu.md`](plan/PLAN-torso-imu.md) | Torso-IMU tracking mode: anchor and base velocity from the chest IMU | implemented offline, not deployed |

## Other topics

| Document | What it records | Its own dateline / status |
|---|---|---|
| [`PLAN-tennis-recovery-sim.md`](plan/PLAN-tennis-recovery-sim.md) | Shadow velocity policy plus automatic recovery transfer during a tennis clip | simulation plan |
| [`PLAN-sensor-watchdog-repair-20261012.md`](plan/PLAN-sensor-watchdog-repair-20261012.md) | Sensor-watchdog repair of 2026-10-12 | 2026-10-12 |
| [`G1-PLAN.md`](plan/G1-PLAN.md) | The G1 implementation plan | agreed; nothing implemented |

## Operator notes

| Document | What it records |
|---|---|
| [`RECEIVE-STALL-DEBUG.md`](operator/RECEIVE-STALL-DEBUG.md) | Enabling `X2_RECEIVE_DEBUG=1` and reading the receive-path diagnostics |
| [`SENSOR-WATCHDOG-DIAGNOSTICS.md`](operator/SENSOR-WATCHDOG-DIAGNOSTICS.md) | The 1 Hz receive diagnostic line, its fields, and what it does and does not prove |
| [`HANDOVER-SENSOR-STALE-EXECUTOR-STALL.md`](operator/HANDOVER-SENSOR-STALE-EXECUTOR-STALL.md) | The 2026-10-28 `sensor_stale` latch: evidence that the IMU was healthy and the executor stalled 336 ms, what is ruled out, and the two open causes |
| [`HANDOVER-REPLAY-VIEWER.md`](operator/HANDOVER-REPLAY-VIEWER.md) | The task, the data contract, and the tool survey for an interactive replay player: what `tools/replay_run.py` already does, the candidate viewers with their step semantics and licences, the acceptance values, and the twelve traps |
| [`REPLAY-VIEWER.md`](operator/REPLAY-VIEWER.md) | Running the interactive replay viewer: launch command, controls, the readout fields, the row-versus-tick rule, the two derived markers and their reference values, and what it does not do |

## Reports

Tennis, stereo and ESS reports moved to the ESS repository on 2026-11-05; the links below
point there. Their index is [`../../ESS/x2/docs/README.md`](../../ESS/x2/docs/README.md).


| Document | What it records |
|---|---|
| [`REPORT-sensor-stale.md`](reports/REPORT-sensor-stale.md) | The `sensor_stale` latch investigation: symptom reproduced, root cause not identified |
| [`REPORT-tennis-joint-rate-limit.md`](reports/REPORT-tennis-joint-rate-limit.md) | The tennis-only target slew limit: what it bounds, the simulator measurement before and after, and the open question about the legs |
| [`REPORT-joint-latency-162-20261124.md`](reports/REPORT-joint-latency-162-20261124.md) | All 31 joints of `.162` at 3 deg, suspended: waist pitch 8.8 ms, waist yaw 31.7 ms, knees 13.2-13.8 ms, the gain set in force at every edge, the ramp-edge exclusion, and why neither transport delay nor loaded-loop phase is identifiable |
| [`REPORT-racket-restitution-map.md`](reports/REPORT-racket-restitution-map.md) | Restitution of the held racket by contact area: 0.60 at the throat, 0.46 at the centre, 0.22 across the face, 0.01 at the tip, all at 2.85 m/s. What it implies for one `solref` pair, and the evidence-ring defect that truncated two sessions |
| [`REPORT-132-stereo-registration.md`](../../ESS/x2/docs/reports/REPORT-132-stereo-registration.md) | The `.132` stereo misregistration: tape fit, held-out check, and the `k`-only topic override |
| [`REPORT-132-ball-pipeline-latency.md`](../../ESS/x2/docs/reports/REPORT-132-ball-pipeline-latency.md) | Stage-by-stage latency of the ball pipeline, the parallel-decode adapter change, the input-path options, and the missing evaluation benchmark |
| [`HANDOVER-132-BALL-PIPELINE.md`](../../ESS/x2/docs/operator/HANDOVER-132-BALL-PIPELINE.md) | The ball pipeline as handed over: installed adapter change, what is ruled out, the missing evaluation, and the traps |
| `.236` head stereo (in the ESS repository): [`REPORT-236-head-stereo-missing.md`](../../ESS/x2/docs/reports/REPORT-236-head-stereo-missing.md), [`REPORT-236-head-stereo-recovery-review.md`](../../ESS/x2/docs/reports/REPORT-236-head-stereo-recovery-review.md), [`REPORT-236-vs-132-camera-comparison.md`](../../ESS/x2/docs/reports/REPORT-236-vs-132-camera-comparison.md) | The `.236` head stereo fault, its review, and the comparison with `.132` |

## Evidence and tooling elsewhere in this repository

| Location | Content |
|---|---|
| `orchestration/` | Dated acceptance, handoff and engagement records, for example `orchestration/FLOW-RUNNER-ACCEPTANCE-20261017.md`, `orchestration/GPU-D5-FIRST-RUNS-20261017.md`, `orchestration/2026-10-16/FLOW-D5-SIM-ENGAGEMENT-20261016.md` |
| `logs/diagnostics/` | Per-investigation reports, manifests and measurements |
| `analysis/` | Analysis tools with their own `README.md` (replay controller, native capture, root-state estimator) |
| `shim/` | The simulator shim, `shim/README.md` |

## Keeping this index correct

1. Add one row when you add a document, in the group it belongs to.
2. Quote the document's own `Status:` line; do not restate or refresh its status here.
3. Do not list run artifacts. They belong under `orchestration/` or `logs/diagnostics/`, and they
   are dated by their path.
4. If a document becomes history (superseded, or its code path was deleted), keep the row and say
   so in the status column. A deleted plan is still the design record of its date.
