#pragma once

#include <onnxruntime_cxx_api.h>

#include <Eigen/Dense>
#include <aimdk_msgs/msg/joint_command_array.hpp>
#include <aimdk_msgs/msg/joint_state_array.hpp>
#include <aimdk_msgs/srv/get_system_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joy.hpp>

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <termios.h>
#include <thread>
#include <vector>

#include "x2_rl_deploy_controller/ball_observation_provider.h"
#include "x2_rl_deploy_controller/canonical_command_trace.h"
#include "x2_rl_deploy_controller/command_composition.h"
#include "x2_rl_deploy_controller/evidence_log.h"
#include "x2_rl_deploy_controller/inference_trace.h"
#include "x2_rl_deploy_controller/hardware_config.h"
#include "x2_rl_deploy_controller/hardware_sensor_types.h"
#include "x2_rl_deploy_controller/joint_command_pipeline.h"
#include "x2_rl_deploy_controller/joint_history.h"
#include "x2_rl_deploy_controller/mocap_frame_check.h"
#include "x2_rl_deploy_controller/native_profile.h"
#include "x2_rl_deploy_controller/policy_adapter.h"
#include "x2_rl_deploy_controller/policy_family_host.h"
#include "x2_rl_deploy_controller/policy_loader.h"
#include "x2_rl_deploy_controller/receive_diagnostics.h"
#include "x2_rl_deploy_controller/receive_debug.h"
#include "x2_rl_deploy_controller/runtime_policy_logic.h"
#include "x2_rl_deploy_controller/safety_supervisor.h"
#include "x2_rl_deploy_controller/tracking_adapter.h"
#include "x2_rl_deploy_controller/twist_command_source.h"
#include "x2_rl_deploy_controller/vendor_tracking_adapter.h"
#include "x2_rl_deploy_controller/velocity_adapter.h"

#include "x2_rl_deploy_controller/policy_manager.h"
#include "x2_rl_deploy_controller/sim_harness_release_listener.h"
#include "x2_rl_deploy_controller/source_runners.h"

#include "x2_rl_deploy_controller/arbiter_bridge.h"
#include "x2_rl_deploy_controller/robot_model.h"

class JointPoseRunner;

/**
 * @brief Hardware standing-test runtime (plan stages B-F).
 *
 * One process, three rates: a 500 Hz control loop (watchdogs, pipeline, publish), a 50 Hz
 * inference worker (ONNX never runs on the safety loop), and the ROS executor thread for
 * subscriptions. Keyboard input runs on its own thread; PS5 arrives via /joy.
 *
 * Modes (design section 8): OBSERVE_ONLY -> DAMPING -> JOINT_DEFAULT_TRANSITION/HOLD ->
 * RL_BLEND/RL_ACTIVE, plus LATCHED_DAMPING. Transitions are explicit operator inputs;
 * there is no automatic progression. The latch is irreversible in-process.
 *
 * In observe-only the command publishers are never constructed (asserted at startup), the
 * pipeline runs in "compute but do not publish" mode, and the run cannot enter a
 * command-producing state.
 */
class HardwareRuntime : public rclcpp::Node
{
 public:
  enum class Mode
  {
    OBSERVE_ONLY = 0,
    DAMPING = 1,
    JOINT_DEFAULT_TRANSITION = 2,
    JOINT_DEFAULT_HOLD = 3,
    RL_BLEND = 4,
    RL_ACTIVE = 5,
    LATCHED_DAMPING = 6,
  };

  /// True in a mode that commands a target: the joint-default transition and hold, the RL blend
  /// and RL active states.  The safety watchdogs (sensor freshness, 500 Hz loop gap, joy) run
  /// ONLY here, and the runtime passes this value to them every control cycle.
  ///
  /// DAMPING (the process's start state), LATCHED_DAMPING and OBSERVE_ONLY command nothing, so a
  /// stale sample, a scheduling freeze or a lost pad cannot make the robot move: the joints are
  /// limp or the launch has no publishers at all.  Latching there only aborts a run that has not
  /// started, which is exactly what a 100 ms scheduling freeze during startup used to do (see
  /// docs/reports/REPORT-sensor-stale.md, 2026-11-07).
  ///
  /// The gate is evaluated every cycle, never latched itself: the first cycle after a commanding
  /// mode is entered tests the ages as they are at that moment, so a stream that is genuinely dead
  /// then still latches at once.  A loop gap measured while nothing was commanded is discarded by
  /// CheckLoopGap, so entering a command mode cannot fire on an earlier freeze.
  ///
  /// The tilt (fall) watchdog is deliberately narrower and does not use this: it latches only in
  /// RL_BLEND/RL_ACTIVE, because a large sustained tilt is legitimate during joint-default rigging.
  static constexpr bool CommandingMode(Mode mode)
  {
    return mode == Mode::JOINT_DEFAULT_TRANSITION || mode == Mode::JOINT_DEFAULT_HOLD ||
           mode == Mode::RL_BLEND || mode == Mode::RL_ACTIVE;
  }

  /// @param config_path path to config/hardware/x2_standing.yaml
  /// @param observe_only true: never construct publishers, never leave OBSERVE_ONLY
  /// @param control_input "keyboard" (only shipped choice; ps5 requires ros-humble-joy)
  /// @param prepared optional already-validated launch payload from PrepareControllerLaunch.
  ///        When non-null the node adopts its checked byte-backed sessions/specs and shared
  ///        command-readiness result instead of re-resolving and reopening the models. This
  ///        is the single check/run preparation path: --check-config and --hardware run the
  ///        identical validation and the node never reopens a possibly-different asset.
  /// @param arbiter_bridge optional Arbiter integration seam (default nullptr = every native
  ///        launch). When set: feedback subscriptions use the bridge's HAL namespace, ZERO HAL
  ///        command publishers are constructed, the composed command goes to the bridge as an
  ///        Arbiter candidate frame, and the stdin keyboard thread is NOT started (the managed
  ///        entry owns the console socket path). Native behaviour is unchanged without it.
  HardwareRuntime(const std::string &node_name, const std::string &config_path, bool observe_only,
                  const std::string &control_input, const std::string &tracking_policy = "",
                  const std::string &policy_dir = "", PreparedLaunch *prepared = nullptr,
                  x2::arbiter::RuntimeBridge *arbiter_bridge = nullptr);
  ~HardwareRuntime() override;

  // Called from normal program flow: stop/join runtime threads, then flush evidence.
  void Shutdown();

  /// Ask the control loop to stop (signal-handler safe: sets one atomic flag).
  void RequestStop() { running_ = false; }

  /// Opt-in debug instrumentation; otherwise this uses the unchanged rclcpp::spin path.
  void Spin();

  /// Which policy the observation/inference/pipeline currently run. Switched only at RL
  /// engagement (keyboard 'a'+'3' standing, 'a'+'4' the selected PPO tracking model, 'a'+'5' the
  /// SDK vendor tracking policy, 'a'+'7' the joint-pose bundle); a command run that has no
  /// selected bundle stays STANDING.
  enum class ActivePolicy
  {
    STANDING,
    TRACKING,
    VENDOR_TRACKING,
    JOINT_POSE_TRACKING = 6,
    /// The tennis family: the same velocity runner and adapter as STANDING, over the 105-wide
    /// export whose last observation term is `ball_pos`.  It is a separate value so the evidence
    /// and the console report the tennis policy while it runs, never the standing one.
    TENNIS = 7
  };
  // The policy-family host seam (plan R7) names the same families in the same numeric order, so
  // `ActivePolicyFamily` is one static_cast and no table can drift.  The family id and its names
  // then live in the family's own file instead of in this header.
  static_assert(static_cast<int>(ActivePolicy::STANDING) == static_cast<int>(PolicyFamilyId::STANDING),
                "ActivePolicy::STANDING must match PolicyFamilyId::STANDING");
  static_assert(static_cast<int>(ActivePolicy::TRACKING) == static_cast<int>(PolicyFamilyId::TRACKING),
                "ActivePolicy::TRACKING must match PolicyFamilyId::TRACKING");
  static_assert(static_cast<int>(ActivePolicy::VENDOR_TRACKING) == static_cast<int>(PolicyFamilyId::VENDOR_TRACKING),
                "ActivePolicy::VENDOR_TRACKING must match PolicyFamilyId::VENDOR_TRACKING");
  static_assert(static_cast<int>(ActivePolicy::JOINT_POSE_TRACKING) ==
                    static_cast<int>(PolicyFamilyId::JOINT_POSE_TRACKING),
                "ActivePolicy::JOINT_POSE_TRACKING must match PolicyFamilyId::JOINT_POSE_TRACKING");
  static_assert(static_cast<int>(ActivePolicy::TENNIS) ==
                    static_cast<int>(PolicyFamilyId::TENNIS),
                "ActivePolicy::TENNIS must match PolicyFamilyId::TENNIS");
  /// The host seam's family id for one ActivePolicy value.
  static constexpr PolicyFamilyId ActivePolicyFamily(ActivePolicy p)
  {
    return static_cast<PolicyFamilyId>(static_cast<int>(p));
  }

  /// The ONE mode the mocap frame self-check may measure in: the standing RL lane (the a+3 lane).
  ///
  /// The mode gate matters as much as the family gate.  `active_policy_` is a compatibility mirror
  /// that starts at STANDING before any manager owns a policy, so a family-only gate measured the
  /// robot during JOINT_DEFAULT_HOLD and DAMPING as well.  Run 20261111T032906Z shows it: the
  /// warning fired 19 s into the joint-default hold, 16 s BEFORE the standing policy was requested.
  /// Both terms are required: RL_ACTIVE alone would still measure the tennis lane.
  static constexpr bool FrameCheckLaneActive(Mode mode, ActivePolicy policy)
  {
    return mode == Mode::RL_ACTIVE &&
           ActivePolicyFamily(policy) == PolicyFamilyId::STANDING;
  }
  /// The evidence/console name of a policy.  A family that has a host (plan R7) supplies its
  /// own name from its own file; every family without a host takes its label from the one label
  /// function in policy_family_owner.h, so no label literal is repeated here.
  static const char *ActivePolicyName(ActivePolicy p)
  {
    if (const PolicyFamilyHost *family = FindPolicyFamilyHost(ActivePolicyFamily(p))) {
      return family->EvidenceIdentity().active_policy_name;
    }
    return PolicyFamilyLabel(ActivePolicyFamily(p));
  }

  /// Query the robot's system state once (GetSystemState) and record it in the evidence
  /// manifest + a startup event. Read-only: the controller never migrates the robot
  /// (design section 10.2; the launcher's Develop_MC gate owns migration). Must be called
  /// AFTER construction (uses shared_from_this; the constructor cannot). In command mode
  /// a non-Develop_MC state additionally logs an ERROR + a system_state_warning event.
  /// Returns the state name, or "" when the service is unreachable within the timeout.
  std::string QueryAndRecordSystemState();

  // --- Arbiter candidate-only entry accessors (inert in every native launch) ---------
  // Read-only observations of the private runtime state, plus the managed console byte
  // path. They exist so the separate managed entry (src/arbiter/) can drive the SAME
  // business state machine the native keyboard drives, without widening native access.
  // Defined in src/arbiter/arbiter_runtime_seams.cc; no native file calls them.

  /// Current mode (atomic read of mode_).
  Mode CurrentMode() const { return mode_.load(std::memory_order_acquire); }
  /// Current active policy (atomic read of active_policy_).
  ActivePolicy CurrentActivePolicy() const { return active_policy_.load(std::memory_order_acquire); }
  /// True once the JOINT_DEFAULT hold's trajectory has completed (and it has run at least once).
  bool JointDefaultComplete() const;
  /// The policy manager's current owner id ("" before any engagement). Lock-free snapshot.
  std::string PolicyOwner() const;
  /// True once the safety supervisor latched (irreversible for this process).
  bool SafetyLatched() const { return safety_.latched(); }
  /// The latch reason with every byte outside [A-Za-z0-9_.-] replaced by '_' (protocol-safe word).
  std::string SafetyLatchWord() const;
  /// Monotonic microseconds of the last ACCEPTED manager command (a genuinely new action,
  /// never a republish), or 0 before the first acceptance. This is the instant the native
  /// 500 Hz loop would start republishing a new target, so it is also the candidate frame's
  /// original action generation time. (Non-const: it briefly locks the inference mutex.)
  long long LatestAcceptedActionUs();
  /// The stamp a candidate frame must carry right now: the last accepted action time in
  /// every commanding mode (a republish keeps the action's own time), the compose time in
  /// the damping modes (each damping dispatch is recomputed from measured state).
  long long CandidateStampUs();
  /// True when every armed sensor group is fresh: the managed entry refuses to engage the
  /// business (which commands the robot through the arbiter) before real feedback exists.
  bool ArbiterSensorsFresh() const;
  /// Public wrapper of the near-stillness switch gate (gyro norm + max leg-joint
  /// velocity) for the managed entry's release readiness.
  bool SwitchGateOk(double *ang_vel_norm, double *max_leg_joint_vel) const
  {
    return SwitchVelocityGateOk(ang_vel_norm, max_leg_joint_vel);
  }
  /// Managed-entry forwards of the operator requests the native keyboard thread issues
  /// (the JOINT_DEFAULT hold '2' and the standing lane 'a'+'3'). The managed preparation
  /// and release paths walk the same business sequence an operator would.
  void ArbiterRequestJointDefault() { RequestJointDefault(); }
  void ArbiterRequestStandingPolicy() { RequestStandingPolicy(); }
  /// One byte from the managed console socket: the same interception the native
  /// KeyboardLoop applies (twist escape sequences first, then the key handler).
  void ManagedConsoleByte(char ch);
  /// Drop an unexecuted arm-modifier ('a') pending from the console: called by the managed
  /// entry while it holds the same gate mutex the console byte path is checked under.
  void ResetConsolePending();

 private:
  // --- data --------------------------------------------------------------------------
  // One value type per measurement shape; the definitions live in hardware_sensor_types.h so this
  // header stays inside the structure limit.  The aliases keep every existing name working.
  using JointSample = x2::JointSample;
  using SensorImu = x2::SensorImu;
  using SensorBoard = x2::SensorBoard;

  // --- setup -------------------------------------------------------------------------
  bool LoadPolicy();
  bool LoadTrackingPolicy();
  bool LoadVendorTrackingPolicy();
  // Adopt the already-validated sessions/specs/metadata from a PrepareControllerLaunch
  // payload. Moves each LoadedPolicy's checked byte-backed session into the runtime fields
  // that LoadPolicy/LoadTrackingPolicy/LoadVendorTrackingPolicy would otherwise fill, so the
  // node reuses exactly the bytes that --check-config validated. Returns false and reports
  // the adapter/setup error on an unexpected payload.
  bool AdoptPreparedPolicies(PreparedLaunch *prepared, std::string *error);
  void AdoptStandingPolicy(LoadedPolicy *loaded);
  bool AdoptTrackingPolicy(LoadedPolicy *loaded, std::string *error);
  bool AdoptVendorTrackingPolicy(LoadedPolicy *loaded, std::string *error);
  /// Adopt one verified joint-pose closure: retain the tracker session, metadata, statistics and
  /// reference bytes, then hand the family contract to the registered host.  It adds no
  /// state-source or launch-mode gate; the descriptor declares none.
  bool AdoptJointPosePolicy(LoadedPolicy *loaded, std::string *error);
  // Shared constructor tail run by both the resolve path and the prepared-payload path:
  // joint tables, native profile, pipeline/safety, evidence manifest, IO, and threads.
  void ConstructRuntime();
  void BuildJointTables();
  void CreateSubscriptions(const rclcpp::QoS &qos);
  void CreatePublishers(const rclcpp::QoS &qos);
  /// Log one ball-estimate line (the estimate the observation is built from, or the provider's
  /// refusal reason) at the control loop's bounded rate, including how many observations have
  /// carried the zero placeholder for a missing ball. Evidence only; it never feeds a command.
  void RecordBallObservationEvidence();
  /// Run every evidence record: the bounded-rate lines, and the per-tick warning-only mocap frame
  /// self-check. Evidence only: it reads sensors and providers, and never a command or a policy
  /// input.  It is called once per control tick before every `continue`, so the self-check sees
  /// every tick.
  void RecordBoundedEvidence(long long now_us);

  /// The motion-capture frame self-check: one call per control tick.  It consumes the console's 'c'
  /// request, and then - only while a window is open - reads the newest body pose and the leg
  /// hinges, runs `CheckMocapFrame`, and reports the window's pass/fail counts.  It never changes a
  /// mode or a command; `MocapFrameCheckWindow` owns the counts.
  void RecordMocapFrameCheck(long long now_us);

  // Pipeline parameters in a given joint order (limits are name-keyed and shared;
  // the measured native-profile JD arrays are ordered by the argument joint order).
  JointCommandPipeline::Params BuildPipelineParams(const std::vector<std::string> &joint_order);

  // --- callbacks (executor thread) ---------------------------------------------------
  // `topic` is the fixed receive-diagnostics topic of this group; the subscription that
  // creates the callback carries it, so no callback looks a group name up.
  void JointStateCallback(const std::string &group, x2_rl_deploy_controller::ReceiveTopic topic,
                          const aimdk_msgs::msg::JointStateArray::SharedPtr msg);
  void TorsoImuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);
  void ChestImuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);
  void JoyCallback(const sensor_msgs::msg::Joy::SharedPtr msg);

  // --- inference worker (50 Hz) ------------------------------------------------------
  void InferenceLoop();
  // --- manager integration (50 Hz owner thread) --------------------------------------
  void TickManager();
  bool FeedManagerObservations(std::string *error);
  bool BuildManagerObservation(const std::string &runner_id, ActivePolicy policy,
                               std::string *error);
  bool PublishManagerCommand(const PublishedCommand &command);
  bool RequestManagerOwnership(const std::string &runner_id, ActivePolicy policy,
                               std::string *error = nullptr);
  void SyncActivePolicyFromManager();
  void ConfigurePolicyManager();

  double latest_result_ms();

  // --- control loop (500 Hz) ---------------------------------------------------------
  void ControlLoop();
  // Takes one board snapshot the caller copied: pelvis and waist come from the same snapshot.
  // Shared by live tracking observations, fresh engagement and policy switches.
  // `anchor` comes from the immutable loaded contract (tracking_adapter_.selected_anchor())
  // and selects the measured source: PELVIS uses the validated/normalized pelvis IMU
  // quaternion directly (no waist FK), TORSO keeps the measured waist FK chain.
  /// Measured body-to-world orientation of the contract's anchor, from the IMU source the
  /// contract resolved (pelvis IMU, pelvis IMU + waist FK, or the measured torso IMU).
  /// Takes a snapshot the caller already copied: it holds no sensor lock. Never falls back to
  /// another source.
  bool ReadTrackingAnchorOrientation(const SensorBoard &board, const AnchorContract &contract,
                                     Eigen::Quaternionf *orientation, std::string *error) const;
  /// Same, from a snapshot this call copies itself. For request paths that hold no board; it takes
  /// each stream lock once and holds none while the anchor is computed.
  bool ReadTrackingAnchorOrientation(const AnchorContract &contract, Eigen::Quaternionf *orientation,
                                     std::string *error) const;

  // --- sensor snapshot access ----------------------------------------------------------
  // Every accessor takes ONE stream lock at a time and returns by value, so no caller holds a
  // lock across computation and no caller can hold two streams at once.

  /// Copy all six streams into one board.  The streams are sampled microseconds apart in the
  /// fixed order 0..5; a writer of any stream is blocked only while that stream is copied.
  void CopySensorBoard(SensorBoard *out) const;
  /// Feed the 50 Hz measured-joint ring from one board copy, stamped with the time the values
  /// describe (ROS now minus the worst joint receipt age).  Inference thread only.
  void FeedJointHistory();
  /// Copy one joint group's samples (index 0..3) into `out`, which is cleared first.
  void CopyJointStream(std::size_t stream, std::map<std::string, JointSample> *out) const;
  /// Copy one named joint's sample.  False when that joint has never been received.
  bool CopyJoint(const std::string &name, JointSample *out) const;
  SensorImu CopyTorsoImu() const;
  SensorImu CopyChestImu() const;
  void PublishGroupCommands(const std::map<std::string, double> &position,
                            const std::map<std::string, double> &stiffness,
                            const std::map<std::string, double> &damping);
  void PublishDamping();
  void EnterLatchedDamping(const std::string &reason, const std::string &detail);

  /// Cheap, immutable receive-path snapshot for the latch record: copies the fixed topic array
  /// under the helper lock and samples BOTH clocks here, at the capture instant - the
  /// monotonic receive clock and the header (source) clock.  It formats nothing, writes
  /// nothing and allocates no log line, so it is safe to call before the damping dispatch.
  /// `now_mono_us` in the result is the sampled instant every derived age is measured against.
  x2_rl_deploy_controller::ReceiveSnapshot CaptureReceiveDiagnostics();

  /// Format and write one receive-path diagnostics line from a captured snapshot.  This is the
  /// only place that formats or writes; capture and emission are deliberately separate.  The
  /// line prints the sampled clock, the source clock, the delay between sampling and this
  /// emission (`emit_lag_us`), and one record per topic: counts, in-flight callbacks, entry age
  /// and time, completion time, receipt age, callback gap, sensor-lock wait, callback duration,
  /// header-stamp delta, header-stamp state and header age.  The control loop calls it at 1 Hz,
  /// so command, observe-only and latched modes all report, and exactly once for the latch
  /// record, after the first damping dispatch.  Every call records the line as one evidence
  /// event, and no call writes the periodic line to the console: one ~1.4 kB line per second
  /// made an interactive console unusable.  Only the latch record also prints, as one warning.
  /// Never called per message and never from a callback.
  void EmitReceiveDiagnostics(const x2_rl_deploy_controller::ReceiveSnapshot &snapshot, bool at_latch);

  // --- input (keyboard thread) -------------------------------------------------------
  void KeyboardLoop();
  void StopThreads();
  void RestoreTerminal();
  void HandleKey(char key);
  void PrintHelp();
  void PrintStatus();

  // Operator requests: one explicit transition per key press.
  void RequestJointDefault();
  /// 'c': ask the control loop to open one mocap frame self-check window.  The key is accepted only
  /// in the a+3 standing lane; nothing is measured when no window is open.
  void RequestMocapFrameCheck();
  void RequestStandingPolicy();
  void RequestTrackingPolicy(bool with_recovery = false);
  void RequestVendorTrackingPolicy();
  /// The joint-pose family's a+7 request.  The host owns the ordered refusals; this method owns
  /// the manager ownership request and the mode/evidence effects, exactly like the other families.
  void RequestJointPosePolicy();
  /// The tennis family's a+t request.  The host owns the ordered refusals, including the gate on
  /// a first ball estimate; this method owns the manager ownership request and the mode/evidence
  /// effects, exactly like RequestStandingPolicy without its mid-RL switch.
  void RequestTennisPolicy();
  /// Run one registered family's engage request.  The keyboard asks every registered host for
  /// its own byte (see HandleKey), so this only names the runtime method that performs the
  /// effects for the family the host selected - one line per family, and no rule of its own.
  void RequestFamilyEngage(PolicyFamilyId family);
  // Probe inference for the tracking reference at a motion frame: the model's reference
  // outputs depend only on time_step, so the observation can be zeroed.
  bool ProbeTrackingReference(double time_step, Eigen::VectorXf *ref_pos, Eigen::VectorXf *ref_vel,
                              Eigen::MatrixXf *body_quat_w);
  bool ProbeVendorTrackingReference(double time_step, Eigen::VectorXf *ref_pos, Eigen::VectorXf *ref_vel);
  const PolicyMetadata &ActiveMetadata() const;
  double ActiveGainMultiplier() const;
  bool ActiveIsMotionPolicy() const;

  /// Near-stillness gate for a mid-RL policy switch: torso gyro norm and max leg-joint
  /// velocity, from one measured snapshot. Returns true when both are below the
  /// configured switch thresholds, and reports the measured values for the refusal log.
  bool SwitchVelocityGateOk(double *ang_vel_norm, double *max_leg_joint_vel) const;

  /// Shared tail of Request{Standing,Tracking}Policy when a policy is already RL_ACTIVE:
  /// gates on stillness, re-inits the pipeline to the target policy's metadata with the
  /// short switch blend, and blends from the currently measured pose and published gains.
  /// Returns false (refused, warning logged, nothing changed) when the gate fails.
  bool SwitchActivePolicy(bool to_tracking);

  // Simulation wrapper state (config `sim:` block; inert in every robot config). The
  // harness release is one-shot per process (the bandhook shim latches it anyway, but the
  // controller also refuses to write twice so a bad path cannot spam). The settle window
  // pins the motion reference while the released robot drops out of the bands.
  bool                              sim_configured_{false};
  std::atomic<bool>                 sim_harness_released_{false};
  // The tennis ball's weld is a separate latch: one-shot per process, and independent of the
  // harness flag above so `sim.ball_release.mode: key` can hold the ball after the band lets go.
  std::atomic<bool>                 sim_ball_released_{false};
  std::atomic<bool>                 sim_settle_active_{false};
  std::chrono::steady_clock::time_point sim_settle_start_{};

  // Sim recovery state (tennis motion -> standing handover). Active only when
  // cfg_.sim.recovery.enabled && tracking is active.
  bool                               recovery_configured_{false};
  bool                               recovery_model_hash_validated_{false};
  // Handover bookkeeping
  std::atomic<bool>                  recovery_triggered_{false};
  double                             recovery_end_frame_{0.0};
  double                             recovery_early_frame_{0.0};
  double                             recovery_blend_s_{0.0};
  long long                          recovery_switch_seq_{0};
  long long                          recovery_switch_us_{0};

  /// Sim wrapper: one-shot harness release (bandhook ctrl file). Called from the control
  /// loop on the first accepted TRACKING inference after engagement — the reference has
  /// been probed and yaw-aligned by then, matching the old controller's "release only
  /// after alignment" rule. Returns true when the release command was written.
  bool SimReleaseHarness();

  /// Sim wrapper: one-shot tennis-ball release (`ball_release` in the same ctrl file). The
  /// bandhook shim latches it separately from the harness, so the ball can stay welded after the
  /// band lets go and drop when the operator asks. `sim.ball_release.mode` decides who calls it:
  /// `on_engage` from the harness-release path, `key` from the console byte, `never` nobody.
  /// Returns true when the command was written.
  bool SimReleaseBall();

  /// Write one complete line to the bandhook ctrl file atomically (tmp file + rename), which is
  /// the protocol the shim accepts. `what` names the evidence event on failure.
  bool WriteHookCommand(const std::string& command, const char* what);

  /// The console byte that drops the tennis ball (`sim.ball_release.mode: key`).  Split out of
  /// HandleKey so the key switch stays inside the structure limit; the refusals are the whole
  /// body because "this launch has no ball key" must be said, not silently ignored.
  void ReleaseBallFromConsole(char key);
  /// 'c': true when the byte asked for a mocap frame check window (split out of HandleKey).
  bool FrameCheckKey(char key);
  /// Sim wrapper: settle-hold bookkeeping around the harness release. Starts the hold
  /// window when the release fires; ends it after settle_s and un-pins the reference.
  void SimUpdateSettle();

  /// Sim recovery: probe the loaded tracking ONNX model to find the first time_step
  /// where the reference output stops changing (the ONNX clamp boundary). Returns the
  /// first clamped time_step (= time_step_total = motion table length) or 0 on failure.
  double ProbeMotionEndFrame();

  /// Sim recovery: check if the motion clock has reached the configured endpoint.
  bool RecoveryHandoverReady() const;

  /// Sim recovery: execute the handover from tracking to standing policy. Called from
  /// the control loop when handover is ready. Returns false on error (latches damping).
  bool ExecuteRecoveryHandover();

  /// Sim recovery: arm the automatic handover for the current tracking
  /// session. Called from RequestTrackingPolicy(with_recovery=true) or by keyboard a+6.
  void ArmRecovery();

  // --- helpers -----------------------------------------------------------------------
  static long long NowUs();
  static long long UsOfStamp(int32_t sec, uint32_t nsec);
  bool MapMetadataToGroups(std::string *error);  ///< resolve metadata joint order -> group arrays
  void RecordSample(long long worst_sensor_age_us);

  /// The last accepted raw action of the manager's current owner, for the evidence record.
  /// Source-family runners expose their accepted previous action. The JOINT_DEFAULT hold has no
  /// raw action and returns empty, as does an unknown owner or a lane that is gone. Called from
  /// the manager thread after Tick() returned, so the manager holds no runner lock during
  /// inference.
  std::vector<double> OwnerAcceptedRawAction(const std::string &owner) const;

  // --- members -----------------------------------------------------------------------
  HardwareConfigLoad   config_load_;
  HardwareConfig       cfg_;  bool                 observe_only_{false};
  bool                 named_policy_mode_{false};
  std::string          selected_policy_name_;
  std::string          selected_policy_dir_;
  ResolvedPolicySpec   selected_policy_spec_;
  std::string          control_input_{"keyboard"};

  // Explicit manager authority. `active_policy_` below is a compatibility mirror used by
  // evidence and legacy predicates; ownership requests and the publishable command come only
  // from this manager after configuration completes.
  std::unique_ptr<PolicyManager> policy_manager_;
  std::unique_ptr<SimHarnessReleaseListener> sim_release_listener_;
  mutable std::mutex policy_manager_mutex_;
  std::atomic<Tick> policy_manager_tick_{0};
  StandingRunner *standing_runner_{nullptr};
  /// The tennis family's runner: the same runner class and the same ONNX session as the standing
  /// runner, registered under its own manager id so the manager, the evidence and the console
  /// name the tennis policy.  Non-null only when the loaded export declares the `ball_pos` term.
  StandingRunner *tennis_runner_{nullptr};
  TrackingRunner *tracking_runner_{nullptr};
  VendorRunner *vendor_runner_{nullptr};
  JointDefaultRunner *joint_default_runner_{nullptr};
  JointPoseRunner *joint_pose_runner_{nullptr};

  /// The operator velocity intent (`command.twist`), created once and shared by every velocity
  /// runner this launch adopts, so a policy switch mid-run keeps a held key.  It is never null
  /// after adoption: an absent block resolves to the zero source.
  std::shared_ptr<x2::d5::TwistCommandSource> twist_command_source_;
  /// Non-null only when `command.twist.source` is "keyboard": the console byte path feeds this
  /// instance, and it is the same object the runners read.
  std::shared_ptr<x2::d5::KeyboardTwistSource> keyboard_twist_source_;
  /// Create `twist_command_source_` from the config.  Idempotent: the first adoption wins, which
  /// is what makes the source outlive a policy handover.
  void ConfigureTwistCommandSource();

  // Evidence: bounded per-tick runner-input cache and its lock. BuildManagerObservation writes
  // one entry per lane during the tick; TickManager reads it after the tick to build the coherent
  // evidence bundle for the owner the manager actually committed.
  mutable std::mutex   manager_evidence_mutex_;
  ManagerEvidenceCache manager_evidence_cache_;


  // Model + adapter.
  std::shared_ptr<Ort::Env>     ort_env_;
  std::unique_ptr<Ort::Session> ort_session_;
  std::vector<std::string>      ort_input_names_;
  std::vector<std::string>      ort_output_names_;
  PolicyMetadata                metadata_;
  // Serialized while the checked sessions are still owned by LoadedPolicy. These records
  // become the evidence manifest's declared contracts; they are not regenerated from a
  // path after startup validation.
  std::string                   standing_policy_contract_json_;
  std::string                   selected_policy_contract_json_;
  std::vector<std::string>      optional_policy_contract_jsons_;
  std::string                   standing_policy_model_sha256_;
  // The alternative export for the 'a'+3 standing lane, loaded only when the config declares
  // `standing_policy`.  It replaces `ort_session_`/`metadata_` in that ONE lane: this export has a
  // different observation width (102, six terms) and action width (31, every joint) from the
  // tennis export in `policy`, so it keeps its own session, metadata and input/output names.
  std::unique_ptr<Ort::Session> standing_export_session_;
  PolicyMetadata                standing_export_metadata_;
  std::string                   standing_export_input_name_;
  std::string                   standing_export_output_name_;
  std::string                   standing_export_contract_json_;
  std::string                   standing_export_model_sha256_;
  bool                          standing_export_configured_{false};
  std::string                   selected_policy_model_sha256_;
  std::string                   tracking_policy_contract_json_;
  std::string                   tracking_policy_model_sha256_;
  std::string                   vendor_policy_contract_json_;
  std::string                   vendor_policy_model_sha256_;


  // and pipeline parameters. Loaded and validated at startup when configured; the keyboard
  // 'a'+'4' engages it (placeholder gains: standing commissioning parameters).
  bool                           tracking_configured_{false};
  std::unique_ptr<Ort::Session>  tracking_session_;
  std::vector<std::string>       tracking_input_names_;
  std::vector<std::string>       tracking_output_names_;
  std::string                    tracking_input_name_;        // "obs"
  std::string                    tracking_time_step_name_;    // "time_step"
  PolicyMetadata                 tracking_metadata_;
  TrackingAdapter                tracking_adapter_;
  // Serializes every tracking_adapter_ call: the request threads run BeginTracking /
  // HoldReference at engagement while the control loop runs UpdateReference /
  // BuildObservation every cycle (the reference state would otherwise tear mid-observation).
  mutable std::mutex              tracking_adapter_mutex_;
  JointCommandPipeline::Params   tracking_pipeline_params_;
  std::vector<std::string>       tracking_body_names_;
  long long                      tracking_ref_seq_{-1};       // last reference consumed

  // Optional joint-pose family (a named joint_pose_tracking bundle).  One reference-free tracker
  // graph, one reference source and one runner; it has no lane and declares no measured-state
  // source, so there is no state-source or launch-mode gate here.
  bool                                   joint_pose_configured_{false};
  std::unique_ptr<Ort::Session>          joint_pose_tracker_session_;
  x2::joint_pose::JointPoseBundlePayload joint_pose_payload_;
  PolicyMetadata                         joint_pose_metadata_;
  AnchorContract                         joint_pose_anchor_contract_;
  JointCommandPipeline::Params           joint_pose_pipeline_params_;
  std::string                            joint_pose_policy_name_;
  std::string                            joint_pose_policy_contract_json_;
  std::string                            joint_pose_policy_model_sha256_;

  // Optional SDK vendor tracking policy (config `vendor_tracking_policy`): its ONNX is
  // paired with the SDK motion_control.yaml because it carries no custom ONNX metadata.
  bool                           vendor_tracking_configured_{false};
  std::unique_ptr<Ort::Session>  vendor_tracking_session_;
  std::string                    vendor_tracking_input_name_;
  std::string                    vendor_tracking_time_step_name_;
  PolicyMetadata                 vendor_tracking_metadata_;
  VendorTrackingAdapter          vendor_tracking_adapter_;
  mutable std::mutex             vendor_tracking_adapter_mutex_;
  JointCommandPipeline::Params   vendor_tracking_pipeline_params_;
  long long                      vendor_tracking_ref_seq_{-1};
  int                            vendor_tracking_end_frame_{0};
  int                            vendor_tracking_warmup_frames_{0};
  // Motion clock snapshot handed to the inference worker with the observation.
  double                         time_step_snapshot_{0.0};
  // Evidence obs field width: max(VelocityObservationWidth, TrackingObsSize) so a run mixing both
  // policies keeps a stable CSV schema (tracking obs is 164, standing 102 or 105 with the tennis
  // ball term).
  long long                      max_obs_size_{0};

  // Measured native profile (Stage A). Loaded when the config asks for measured sources;
  // command mode refuses to start if it is missing or does not cover every policy joint.
  NativeProfile                           native_profile_;
  std::map<std::string, double>           damping_gains_;    // per joint Kd; empty = constants
  std::map<std::string, double>           damping_stiffness_;// per joint Kp (0 in the profile)
  void                                    LoadNativeProfileIfNeeded();
  VelocityAdapter               adapter_;
  std::string                   ort_input_name_;
  std::string                   ort_output_name_;
  // Latest accepted raw action, written only by the control loop.
  std::mutex                    action_mutex_;
  Eigen::VectorXf               latest_raw_action_;
  bool                          latest_raw_action_valid_{false};

  // Joint tables: metadata order <-> group arrays.
  std::vector<std::string> metadata_joints_;             // 31, action order
  std::vector<int>         group_offsets_;               // per group, first index in metadata order
  std::vector<std::vector<std::string>> group_names_;    // per group, names in metadata order
  std::vector<std::string> group_order_;                 // {"arm","head","leg","waist"}
  std::map<std::string, JointArea> name_to_area_;
  /// Joint name -> sensor stream index (0..3), filled once by BuildJointTables. Read-only after
  /// startup, so CopyJoint() may look it up from any thread without a lock of its own.
  std::map<std::string, std::size_t> joint_stream_by_name_;

  // State: one lock per sensor stream, so a callback waits only for a reader of ITS OWN stream.
  // Before this, one mutex covered all six streams and a 31-joint reader postponed every writer,
  // including the IMU's watchdog mark (the mark is written after the lock is taken).
  //
  // Index = ReceiveTopic: 0..3 joint groups (arm, head, leg, waist), 4 = pelvis IMU
  // (/aima/hal/imu/torso), 5 = chest IMU.  A writer takes only its own stream.  A reader takes
  // ONE lock at a time, copies, and releases: never hold two of these.
  static constexpr std::size_t kSensorJointStreams = 4;
  static constexpr std::size_t kTorsoImuStream     = 4;
  static constexpr std::size_t kChestImuStream     = 5;
  static constexpr std::size_t kSensorStreamCount  = 6;
  mutable std::array<std::mutex, kSensorStreamCount>     sensor_stream_mutex_;
  std::array<std::map<std::string, JointSample>, kSensorJointStreams> sensor_joints_;
  SensorImu                  sensor_torso_imu_;
  SensorImu                  sensor_chest_imu_;
  std::atomic<long long>     last_joy_us_{0};

  // Receive-path diagnostics of the HAL sensor callbacks.  Written only by the ROS executor
  // thread (the callbacks); read only by the control loop.  Evidence only: it never feeds the
  // watchdog decision and never changes a sensor value.
  x2_rl_deploy_controller::ReceiveDiagnostics receive_diag_;
  std::shared_ptr<x2_rl_deploy_controller::ReceiveDebug> receive_debug_;
  long long last_receive_diag_us_{0};             // control loop: last 1 Hz diagnostic line
  bool      receive_diag_latch_logged_{false};    // control loop: latch record captured once

  // Inference results (worker -> control loop).
  struct InferenceResult
  {
    // Coherent evidence for the accepted command: owner identity, generation, observation, raw
    // action, sequence and manager duration, all selected from ONE post-tick manager tick. The
    // recorder copies this bundle once under inference_mutex_ so no lock can split it.
    ManagerEvidenceBundle evidence;
    Eigen::VectorXf action;                  // raw action
    // Tracking reference tables from the same inference (worker fills when the tracking
    // branch ran): reference joint_pos/joint_vel at the inferred frame + body quaternion
    // table; the control loop feeds them to the tracking adapter once per sequence.
    Eigen::VectorXf ref_joint_pos;
    Eigen::VectorXf ref_joint_vel;
    Eigen::MatrixXf body_quat_w;             // [bodies, 4]
    bool            has_reference{false};
    ActivePolicy    policy{ActivePolicy::STANDING};
    unsigned long long engagement_generation{0};
    float           reference_lookup_input{0.0F};
    bool            has_reference_lookup_input{false};
    long long       seq{0};

    long long       created_us{0};
    double          inference_ms{0.0};
    bool            valid{false};
  };

  std::mutex        inference_mutex_;
  InferenceResult   latest_inference_;
  long long         inference_seq_{0};

  // Which policy the observation/inference/pipeline are running (engagement switches it).
  std::atomic<ActivePolicy> active_policy_{ActivePolicy::STANDING};
  std::atomic<unsigned long long> engagement_generation_{0};
  ActivePolicy              sim_settle_policy_{ActivePolicy::STANDING};

  // Previous accepted raw action (design section 4.4).
  Eigen::VectorXf    prev_action_;
  bool               prev_action_valid_{false};

  // Pipeline + safety. pipeline_mutex_ serializes every pipeline_ call: the control loop
  // owns it per cycle (Step / JointDefaultStep / BeginEngagement from requests), so a
  // mid-RL policy switch can Reset/Init the pipeline without tearing metadata under a
  // concurrent Step (the request threads run on the keyboard/joy executor).
  SafetySupervisor       safety_;
  JointCommandPipeline   pipeline_;
  CanonicalCommandTraceSink canonical_command_trace_;
  mutable std::mutex     pipeline_mutex_;
  JointCommandPipeline::Params params_;  // standing-policy pipeline parameters (metadata order)
  EvidenceLog            evidence_;
  InferenceTrace         inference_trace_;
  uint64_t               next_snapshot_id_{0};
  std::atomic<long long> accepted_action_seq_{-1};
  std::vector<rclcpp::Subscription<aimdk_msgs::msg::JointStateArray>::SharedPtr> joint_subs_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  // Watched by the safety watchdog only when a loaded policy resolves the torso IMU.
  bool requires_torso_imu_{false};
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr chest_imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  // Tennis ball estimate (Stage 2a). Non-null only when the config declares
  // `hardware.ball_observation`; it feeds whichever ball term the export declares.  The source
  // never ages a value out: it reports the ages, and the term carries them to the actor.
  std::unique_ptr<x2::d5::BallSource> ball_provider_;
  /// The mocap frame self-check's limits, window, joint vectors and one-time-setup flag.
  x2::d5::MocapFrameCheckState mocap_frame_check_;
  /// Set by the console's 'c'; consumed by the next control tick, which opens the window.  An
  /// atomic because the keyboard runs on its own thread and never touches the window itself.
  std::atomic<bool> mocap_frame_check_request_{false};
  /// Measured joints for capture-time ball conversion (fed once per 50 Hz inference tick).
  x2::JointHistory joint_history_;
  long long ball_evidence_us_{0};
  // Observations built for a layout that declares a ball term while no estimate existed.  Written
  // by the inference thread, read by the control thread's 1 Hz evidence line, so it is atomic.
  std::atomic<std::uint64_t> ball_observations_without_estimate_{0};
  std::atomic<bool>          ball_missing_logged_{false};
  x2::BallJointMatchEvidence     ball_joint_match_;  // inference writes, 1 Hz evidence reads


  // Keyboard arm modifier ('a' then '3' within the arm window engages the policy).
  bool      arm_pending_{false};
  long long arm_pending_ms_{0};
  long long last_observed_seq_{-1};

  // Last published gains per joint (blend starts from these when RL engages).
  // Pipeline target per joint, as the lane produced it: the demand BEFORE the joint lock and the
  // torque ceiling rewrite the copy that is published, so `last_published_position_` is what the
  // actuator got.  Only PublishGroupCommands fills it, so an observe-only run, where no lane
  // publishes, leaves the evidence `tgt*` and `cmd_eff*` columns at 0.
  std::map<std::string, double> last_target_position_;
  // Evidence cadence throttle (one sample per inference interval in command mode).
  long long                     last_evidence_us_{0};
  // Last control-loop stale-set transition, by GROUP NAME only.  The comparison must not use
  // the ages: StaleNonCriticalGroups returns a growing age_ms for an unchanged stale set, so an
  // age comparison writes one evidence event per control cycle.  Names are the set identity;
  // the ages are reported in the event detail at each transition.
  std::vector<std::string> last_stale_noncritical_groups_;
  std::map<std::string, double> last_published_position_;
  std::map<std::string, double> last_published_stiffness_;
  std::map<std::string, double> last_published_damping_;
  bool               have_published_{false};

  // Mode.
  std::atomic<Mode>  mode_{Mode::OBSERVE_ONLY};
  Mode               mode_last_{Mode::OBSERVE_ONLY};
  bool               jd_requested_running_{false};  // trajectory in progress
  long long          jd_complete_us_{0};            // when the trajectory completed

  /// Runtime mode as a printable name (evidence/manifest).
  static const char *ModeName(Mode mode)
  {
    switch (mode) {
      case Mode::OBSERVE_ONLY:            return "OBSERVE_ONLY";
      case Mode::DAMPING:                 return "DAMPING";
      case Mode::JOINT_DEFAULT_TRANSITION: return "JOINT_DEFAULT_TRANSITION";
      case Mode::JOINT_DEFAULT_HOLD:      return "JOINT_DEFAULT_HOLD";
      case Mode::RL_BLEND:                return "RL_BLEND";
      case Mode::RL_ACTIVE:               return "RL_ACTIVE";
      case Mode::LATCHED_DAMPING:         return "LATCHED_DAMPING";
    }
    return "UNKNOWN";
  }

  // Threads.
  std::thread control_thread_;
  std::thread inference_thread_;
  std::thread keyboard_thread_;
  std::atomic<bool> running_{true};
  // Finalization runs once, after all runtime threads have stopped.
  std::atomic<bool> shutdown_done_{false};
  std::mutex        termios_mutex_;
  bool              termios_saved_{false};
  struct termios    orig_termios_{};

  // Publishers exist only in command mode (never in observe-only).
  std::map<std::string, rclcpp::Publisher<aimdk_msgs::msg::JointCommandArray>::SharedPtr> group_pubs_;

  // Arbiter candidate-only seam (null in every native launch; set only by the managed
  // entry's constructor argument before ConstructRuntime runs). Not owned: the managed
  // entry keeps the bridge alive for the node's whole lifetime.
  x2::arbiter::RuntimeBridge *arbiter_bridge_{nullptr};

  // Bookkeeping for evidence/manifest.
  long long start_mono_us_{0};
  long long control_cycles_{0};
  double    inference_ms_avg_{0.0};
};
