// HardwareRuntime: construction (`ConstructRuntime`), the 500 Hz control loop, the 50 Hz
// inference loop, the policy-manager command path and the latch.  The ROS IO edge
// (`CreateSubscriptions`, `CreatePublishers`) lives in `hardware_io.cc`.
//
// This is a partial-class split: every hardware_*.cc file in this package defines members of
// the one class declared in hardware_runtime.h.  The file-local helpers the members use live in
// detail/hardware_runtime_internal.h.

#include "x2_rl_deploy_controller/hardware_runtime.h"
#include "x2_rl_deploy_controller/anchor_contract.h"
#include "x2_rl_deploy_controller/ball_source_factory.h"
#include "x2_rl_deploy_controller/policy_catalog.h"
#include "x2_rl_deploy_controller/policy_loader.h"
#include "x2_rl_deploy_controller/ort_value_guard.h"
#include "x2_rl_deploy_controller/runtime_policy_logic.h"
#include "x2_rl_deploy_controller/ort_policy_engine.h"
#include "x2_rl_deploy_controller/x2_kinematics.h"
#include "x2_rl_deploy_controller/frame_timing.h"
#include "x2_rl_deploy_controller/detail/hardware_runtime_internal.h"

#include <onnxruntime_cxx_api.h>

#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <fcntl.h>
#include <map>
#include <sstream>
#include <thread>

// The receive diagnostics live in their own namespace; this translation unit names them
// directly.  These using-declarations are file-local.
using x2_rl_deploy_controller::CallbackTicket;
using x2_rl_deploy_controller::ReceiveDebug;
using x2_rl_deploy_controller::ReceiveCallbackProbe;
using x2_rl_deploy_controller::ReceiveSnapshot;
using x2_rl_deploy_controller::ReceiveTopic;
using x2_rl_deploy_controller::ReceiveTopicName;
using x2_rl_deploy_controller::SourceStampState;
using x2_rl_deploy_controller::TopicDiagnostics;
using x2_rl_deploy_controller::kReceiveTopicCount;

// The file-local helpers of the partial-class split live in one detail header; this
// translation unit names the ones it uses.
using x2::detail::kMetadataJointCount;
using x2::detail::kReceiveDiagPeriodUs;
using x2::detail::TiltFromQuat;
using x2::detail::SteadyUs;

long long HardwareRuntime::NowUs() { return SteadyUs(); }

long long HardwareRuntime::UsOfStamp(int32_t sec, uint32_t nsec)
{
  return static_cast<long long>(sec) * 1000000LL + static_cast<long long>(nsec) / 1000LL;
}

HardwareRuntime::HardwareRuntime(const std::string &node_name, const std::string &config_path, bool observe_only,
                                 const std::string &control_input, const std::string &tracking_policy,
                                 const std::string &policy_dir, PreparedLaunch *prepared,
                                 x2::arbiter::RuntimeBridge *arbiter_bridge)
    : Node(node_name), observe_only_(observe_only), control_input_(control_input),
      arbiter_bridge_(arbiter_bridge)
{
  start_mono_us_ = NowUs();
  mode_ = observe_only_ ? Mode::OBSERVE_ONLY : Mode::DAMPING;

  named_policy_mode_ = !tracking_policy.empty();
  selected_policy_name_ = tracking_policy;
  selected_policy_dir_ = policy_dir;

  // Single check/run preparation path: when main hands over an already-validated
  // PrepareControllerLaunch payload, the node adopts its config, resolved spec, checked
  // sessions, and shared command-readiness result. It never re-resolves or reopens the
  // models, so --check-config and --hardware run identical validation on identical bytes.
  if (prepared != nullptr) {
    config_load_ = std::move(prepared->config_load);
    cfg_ = config_load_.config;
    if (named_policy_mode_) {
      selected_policy_spec_ = prepared->selected_policy_spec;
      const ResolvedPolicySpec &selected = selected_policy_spec_;
      // Project the selected spec into the single experimental slot exactly as the resolve
      // path does, so evidence fields, gains, and the motion clock match --check-config.
      if (selected.family == PolicyFamily::TRACKING) {
        cfg_.tracking.path = selected.model_path;
        cfg_.tracking.expect_input = "obs";
        cfg_.tracking.expect_output = "actions";
        cfg_.tracking.gain_multiplier = selected.effective_gain_multiplier;
        cfg_.tracking.motion.start_frame = selected.start_frame;
        cfg_.tracking.motion.frames_per_tick = selected.frames_per_tick;
        cfg_.vendor_tracking.path.clear();
      } else if (selected.family == PolicyFamily::VENDOR_TRACKING) {
        cfg_.vendor_tracking.path = selected.model_path;
        cfg_.vendor_tracking.vendor_config = selected.vendor_config_path;
        cfg_.vendor_tracking.expect_input = "obs";
        cfg_.vendor_tracking.expect_output = "actions";
        cfg_.vendor_tracking.gain_multiplier = selected.effective_gain_multiplier;
        cfg_.vendor_tracking.motion.start_frame = selected.start_frame;
        cfg_.vendor_tracking.motion.frames_per_tick = selected.frames_per_tick;
        cfg_.tracking.path.clear();
      } else {
        // A bundle policy is loaded from its own resolved payload. Clearing both legacy slots
        // keeps the base config's leftover single-ONNX paths from loading a second policy.
        cfg_.tracking.path.clear();
        cfg_.vendor_tracking.path.clear();
      }
    }
    for (const auto &w : config_load_.warnings) RCLCPP_WARN(this->get_logger(), "config: %s", w.c_str());
    RCLCPP_INFO(this->get_logger(), "hardware config loaded: %s (policy %s)", cfg_.config_path.c_str(),
                cfg_.policy.path.c_str());
    // The command gate uses the same prepared readiness that --check-config reports. This is
    // the shared native-profile + joint-mapping gate, not a divergent runtime-only check.
    if (!observe_only_ && !prepared->command_ready) {
      for (const auto &r : prepared->command_reasons) RCLCPP_ERROR(this->get_logger(), "command gate: %s", r.c_str());
      throw std::runtime_error("command mode requires the operator acknowledgement (observe-only may run)");
    }
    std::string adopt_error;
    if (!AdoptPreparedPolicies(prepared, &adopt_error)) {
      RCLCPP_ERROR(this->get_logger(), "prepared policy adoption failed: %s", adopt_error.c_str());
      throw std::runtime_error("prepared policy adoption failed: " + adopt_error);
    }
    ConstructRuntime();
    return;
  }
  if (named_policy_mode_) {
    // Named policy selection intentionally parses the base config without touching obsolete
    // legacy experiment paths.  The selected sidecar/spec is then projected into the existing
    // single experimental slot, preserving all standing/JD/safety settings.
    if (!LoadHardwareConfigBase(config_path, &config_load_)) {
      for (const auto &e : config_load_.errors) RCLCPP_ERROR(this->get_logger(), "config: %s", e.c_str());
      throw std::runtime_error("hardware config failed validation: " + config_path);
    }
    cfg_ = config_load_.config;
    ResolvedPolicySpec selected;
    std::string select_error;
    if (!ResolveNamedPolicy(cfg_, tracking_policy, policy_dir, &selected, &select_error)) {
      throw std::runtime_error("named tracking policy failed resolution: " + select_error);
    }
    selected_policy_spec_ = selected;
    if (selected.family == PolicyFamily::TRACKING) {
      cfg_.tracking.path = selected.model_path;
      cfg_.tracking.expect_input = "obs";
      cfg_.tracking.expect_output = "actions";
      cfg_.tracking.gain_multiplier = selected.effective_gain_multiplier;
      cfg_.tracking.motion.start_frame = selected.start_frame;
      cfg_.tracking.motion.frames_per_tick = selected.frames_per_tick;
      cfg_.vendor_tracking.path.clear();
    } else if (selected.family == PolicyFamily::VENDOR_TRACKING) {
      cfg_.vendor_tracking.path = selected.model_path;
      cfg_.vendor_tracking.vendor_config = selected.vendor_config_path;
      cfg_.vendor_tracking.expect_input = "obs";
      cfg_.vendor_tracking.expect_output = "actions";
      cfg_.vendor_tracking.gain_multiplier = selected.effective_gain_multiplier;
      cfg_.vendor_tracking.motion.start_frame = selected.start_frame;
      cfg_.vendor_tracking.motion.frames_per_tick = selected.frames_per_tick;
      cfg_.tracking.path.clear();
    } else {
      cfg_.tracking.path.clear();
      cfg_.vendor_tracking.path.clear();
    }
  } else if (!LoadHardwareConfig(config_path, &config_load_)) {
    for (const auto &e : config_load_.errors) RCLCPP_ERROR(this->get_logger(), "config: %s", e.c_str());
    throw std::runtime_error("hardware config failed validation: " + config_path);
  } else {
    cfg_ = config_load_.config;
  }
  for (const auto &w : config_load_.warnings) RCLCPP_WARN(this->get_logger(), "config: %s", w.c_str());
  RCLCPP_INFO(this->get_logger(), "hardware config loaded: %s (policy %s)", cfg_.config_path.c_str(),
              cfg_.policy.path.c_str());

  if (!observe_only_) {
    std::vector<std::string> gate_errors;
    if (!HardwareConfigAllowsCommand(cfg_, &gate_errors)) {
      for (const auto &e : gate_errors) RCLCPP_ERROR(this->get_logger(), "command gate: %s", e.c_str());
      throw std::runtime_error("command mode requires the operator acknowledgement (observe-only may run)");
    }
  }

  // --- policy ------------------------------------------------------------------------
  if (!LoadPolicy()) {
    throw std::runtime_error("policy failed to load or validate");
  }
  if (!cfg_.tracking.path.empty()) {
    if (!LoadTrackingPolicy()) {
      throw std::runtime_error("tracking_policy failed to load or validate");
    }
    tracking_configured_ = true;
  }
  if (!cfg_.vendor_tracking.path.empty()) {
    if (!LoadVendorTrackingPolicy()) {
      throw std::runtime_error("vendor_tracking_policy failed to load or validate");
    }
    vendor_tracking_configured_ = true;
  }

  ConstructRuntime();
}

void HardwareRuntime::ConstructRuntime()
{
  BuildJointTables();

  // --- measured native profile (Stage A) ---------------------------------------------
  LoadNativeProfileIfNeeded();
  // --- pipeline / safety -------------------------------------------------------------
  params_     = BuildPipelineParams(metadata_joints_);
  if (tracking_configured_) {
    tracking_pipeline_params_ = BuildPipelineParams(tracking_metadata_.joint_names);
  }
  if (vendor_tracking_configured_) {
    vendor_tracking_pipeline_params_ = BuildPipelineParams(vendor_tracking_metadata_.joint_names);
  }
  if (joint_pose_configured_) {
    // The pipeline parameters depend on the robot model and the native profile, which are built
    // above; a bundle's own params must not be built before those tables exist.
    joint_pose_pipeline_params_ = BuildPipelineParams(joint_pose_metadata_.joint_names);
  }
  pipeline_.Init(metadata_, params_, &safety_);

  // The standing observation width comes from the loaded export's own observation_names, and
  // LoadPolicy() has already refused every layout the adapter cannot assemble, so this is 102 for
  // the standing export, 105 when the tennis export appends `ball_pos`, and 112 when it appends the
  // `ball_hist_pelvis` history (whose 29-name action order makes the action term 29 wide).
  const int standing_obs_width = VelocityObservationWidth(metadata_);

  // Evidence obs width is fixed for the whole run: a run may engage both policies, and the
  // tracking observation is 164 vs 102/105/112 for standing. Padding keeps the CSV schema stable.
  max_obs_size_ = std::max<long long>(standing_obs_width,
                                      tracking_configured_ ? tracking_adapter_.observation_size() : 0);
  if (vendor_tracking_configured_) {
    max_obs_size_ = std::max<long long>(max_obs_size_, VendorTrackingAdapter::ObsSize(
                                                            static_cast<int>(vendor_tracking_metadata_.joint_names.size())));
  }
  if (joint_pose_configured_) {
    max_obs_size_ = std::max<long long>(max_obs_size_, joint_pose_payload_.contract.observation_dim);
  }

  SafetySupervisor::Thresholds thresholds;
  thresholds.sensor_timeout_ms = cfg_.safety.sensor_timeout_ms;
  thresholds.non_critical_sensor_timeout_ms = cfg_.safety.non_critical_sensor_timeout_ms;
  thresholds.action_timeout_ms = cfg_.safety.action_timeout_ms;
  thresholds.loop_gap_latch_ms = cfg_.safety.loop_gap_latch_ms;
  thresholds.joy_timeout_ms    = cfg_.safety.joy_timeout_ms;
  thresholds.non_critical_groups = cfg_.safety.non_critical_sensor_groups;
  thresholds.unmonitored_groups  = cfg_.safety.unmonitored_sensor_groups;
  thresholds.tilt_limit_deg     = cfg_.safety.tilt_limit_deg;
  thresholds.tilt_sustain_ms    = cfg_.safety.tilt_sustain_ms;
  safety_.SetThresholds(thresholds);

  // Pre-register every sensor group the subscriptions will mark, BEFORE the subscription and
  // control threads start.  A registered group starts unarmed with no timestamp, exactly like
  // a source that has never been seen, so registration can never arm a group or time one out.
  // `group_order_` is the same list CreateSubscriptions iterates, and the requirement-scoped
  // chest IMU stays unarmed until ChestImuCallback actually marks it, so a robot that never
  // publishes a topic is not latched by it.
  {
    std::vector<std::string> sensor_groups = group_order_;
    sensor_groups.emplace_back("torso_imu");
    sensor_groups.emplace_back("chest_imu");
    safety_.RegisterSensors(sensor_groups);
  }

  // The previous-action history is the raw action, `PolicyActionWidth` values wide; the adapter
  // refuses an observation whose history is the wrong width, so it is sized from the export too.
  prev_action_ = Eigen::VectorXf::Zero(PolicyActionWidth(metadata_));

  // --- evidence ----------------------------------------------------------------------
  {
    std::string evidence_error;
    if (evidence_.Configure(cfg_.evidence.dir, cfg_.evidence.ring_buffer_s,
                            1.0 / static_cast<double>(cfg_.command.publish_hz), &evidence_error)) {
      RCLCPP_INFO(this->get_logger(), "evidence: %s (ring %.0f s)", cfg_.evidence.dir.c_str(),
                  cfg_.evidence.ring_buffer_s);
    } else {
      // Loud, not silent: without this the run would end with an empty evidence directory.
      RCLCPP_ERROR(this->get_logger(), "evidence logging DISABLED: %s", evidence_error.c_str());
    }
  }
  evidence_.SetManifestField("evidence_schema_version", "2");
  // Metric scope, stated once so a reader cannot mistake the CSV for policy conditioning or for
  // ONNX-only timing: the obs block is the manager-supplied runner input, and inference_ms is
  // the synchronous PolicyManager::Tick wall time.
  evidence_.SetManifestField("evidence_observation_representation", kEvidenceObservationRepresentation);
  evidence_.SetManifestField("evidence_inference_ms_scope", kEvidenceInferenceMsScope);
  evidence_.SetManifestField("evidence_target_scope", kEvidenceTargetScope);
  evidence_.SetManifestField("observe_only", observe_only_ ? "true" : "false");
  evidence_.SetManifestField("control_input", control_input_);
  evidence_.SetManifestField("config_path", cfg_.config_path);
  evidence_.SetManifestField("policy_path", cfg_.policy.path);
  evidence_.SetManifestField("firmware", cfg_.robot.firmware);
  evidence_.SetManifestField("aimdk_version", cfg_.robot.aimdk_version);
  evidence_.SetManifestField("gain_multiplier", std::to_string(cfg_.policy.gain_multiplier));
  evidence_.SetManifestField("damping_provenance", cfg_.damping.provenance);
  evidence_.SetManifestField("damping_source", cfg_.damping.source);
  evidence_.SetManifestField("joint_default_gain_source", cfg_.joint_default.gain_source);
  evidence_.SetManifestField("joint_default_pose_source", cfg_.joint_default.pose_source);
  // A locked joint changes what the policy reads and what the actuator gets, so every run states
  // it.  "none" keeps a config without the key byte-identical to a build without the feature.
  {
    std::string lock_text = "none";
    for (const auto &[name, angle] : cfg_.joint_lock.angle) {
      if (lock_text == "none") lock_text.clear();
      if (!lock_text.empty()) lock_text += ",";
      lock_text += name + "=" + std::to_string(angle);
    }
    evidence_.SetManifestField("joint_lock", lock_text);
    if (!cfg_.joint_lock.angle.empty()) {
      RCLCPP_INFO(this->get_logger(),
                  "joint lock: %zu joint(s) read a fixed angle and are commanded in damping only "
                  "(stiffness 0): %s", cfg_.joint_lock.angle.size(), lock_text.c_str());
    }
  }
  // The actuator torque ceiling changes what the actuator is given, so every run states it: the
  // nominal ratings are the robot model's, the file carries ratios only, and the resolved N.m
  // range says what the projection can deliver.  "none" for the overrides keeps a config without
  // the block byte-identical to a build without the feature.
  {
    evidence_.SetManifestField("torque_limit_source", "robot_model");
    evidence_.SetManifestField("torque_limit_default_ratio",
                               std::to_string(cfg_.torque_limit.default_ratio));
    std::string ratios = "none";
    for (const auto &[name, ratio] : cfg_.torque_limit.ratio) {
      if (ratios == "none") ratios.clear();
      if (!ratios.empty()) ratios += ",";
      ratios += name + "=" + std::to_string(ratio);
    }
    evidence_.SetManifestField("torque_limit_ratios", ratios);
    if (!cfg_.torque_limit.limit_nm.empty()) {
      double minimum_nm = cfg_.torque_limit.limit_nm.begin()->second;
      double maximum_nm = minimum_nm;
      for (const auto &[name, limit] : cfg_.torque_limit.limit_nm) {
        minimum_nm = std::min(minimum_nm, limit);
        maximum_nm = std::max(maximum_nm, limit);
      }
      evidence_.SetManifestField("torque_limit_min_nm", std::to_string(minimum_nm));
      evidence_.SetManifestField("torque_limit_max_nm", std::to_string(maximum_nm));
    }
  }
  evidence_.SetManifestField("native_profile_path", cfg_.profile.path);
  if (!standing_policy_contract_json_.empty()) {
    std::string policy_contracts = "[" + standing_policy_contract_json_;
    for (const auto &contract : optional_policy_contract_jsons_) policy_contracts += "," + contract;
    policy_contracts += "]";
    evidence_.SetManifestJsonField("policy_contracts", policy_contracts);
  }
  if (named_policy_mode_) {
    evidence_.SetManifestField("selected_policy_name", selected_policy_spec_.name);
    evidence_.SetManifestField("selected_policy_family", PolicyFamilyName(selected_policy_spec_.family));
    evidence_.SetManifestField("selected_policy_mode", "named");
    evidence_.SetManifestField("selected_policy_model_sha256", selected_policy_spec_.model_sha256);
    evidence_.SetManifestField("selected_policy_sidecar_sha256", selected_policy_spec_.sidecar_sha256);
    evidence_.SetManifestField("selected_policy_gain_source", selected_policy_spec_.gain_source);
    evidence_.SetManifestField("selected_policy_effective_gain", std::to_string(selected_policy_spec_.effective_gain_multiplier));
  }
  if (tracking_configured_) {
    evidence_.SetManifestField("tracking_policy_path", cfg_.tracking.path);
    evidence_.SetManifestField("tracking_gain_multiplier", std::to_string(cfg_.tracking.gain_multiplier));
    evidence_.SetManifestField("tracking_start_frame", std::to_string(cfg_.tracking.motion.start_frame));
    evidence_.SetManifestField("tracking_frames_per_tick", std::to_string(cfg_.tracking.motion.frames_per_tick));
  }
  if (vendor_tracking_configured_) {
    evidence_.SetManifestField("vendor_tracking_policy_path", cfg_.vendor_tracking.path);
    evidence_.SetManifestField("vendor_tracking_config_path", cfg_.vendor_tracking.vendor_config);
    evidence_.SetManifestField("vendor_tracking_gain_multiplier", std::to_string(cfg_.vendor_tracking.gain_multiplier));
    evidence_.SetManifestField("vendor_tracking_end_frame", std::to_string(vendor_tracking_end_frame_));
  }
  // Recovery configuration (sim-only automatic handover). Must be configured after
  // Recovery configuration:
  //   1. Auto-detect the tracking policy's motion end frame by probing the ONNX model
  //      for the first time_step where the output stops changing (clamp boundary).
  //   2. If sim.recovery.enabled is true, arm recovery automatically at startup.
  //   3. Keyboard 'a'+'6' arms recovery per-engagement (recommended).
  // The probed endpoint is a local: the effective `recovery_end_frame_` below uses it when the
  // probe succeeds and the configured early-frame override otherwise.
  double probed_end_frame = 0.0;
  if (tracking_configured_ && tracking_session_) {
    probed_end_frame = ProbeMotionEndFrame();
    if (probed_end_frame > 0.0) {
      RCLCPP_INFO(this->get_logger(), "[recovery] auto-detected motion end frame: %.0f", probed_end_frame);
    } else {
      RCLCPP_WARN(this->get_logger(), "[recovery] motion end frame probe failed or returned 0 — recovery unavailable");
    }
  }
  // Store detected endpoint; the effective end_frame uses auto-detected value or config override.
  recovery_end_frame_ = probed_end_frame;
  if (tracking_configured_ && cfg_.sim.recovery.early_frame > 0.0) {
    recovery_early_frame_ = cfg_.sim.recovery.early_frame;
  } else {
    recovery_early_frame_ = recovery_end_frame_;
  }
  recovery_blend_s_ = cfg_.sim.recovery.blend_s;
  // Auto-arm if configured (sim.recovery.enabled: true).
  if (cfg_.sim.recovery.enabled && probed_end_frame > 0.0 && tracking_configured_) {
    recovery_configured_ = true;
    const std::string early_note = recovery_early_frame_ != recovery_end_frame_
                                        ? " (early " + std::to_string(recovery_early_frame_) + ")" : "";
    const char* const blend_note = recovery_blend_s_ > 0.0 ? " blend" : " direct";
    RCLCPP_INFO(this->get_logger(), "[recovery] auto-armed: handover at frame %.0f%s%s blend %.2f s",
                recovery_end_frame_, early_note.c_str(), blend_note, recovery_blend_s_);
  }

  // Sim wrapper manifest fields: a harness rehearsal run is recognizable in the evidence
  // long after the fact (the bandhook release is invisible in the joint data).
  sim_configured_ = cfg_.sim.release_harness;
  if (sim_configured_) {
    evidence_.SetManifestField("sim_release_harness", "true");
    evidence_.SetManifestField("sim_settle_s", std::to_string(cfg_.sim.settle_s));
    evidence_.SetManifestField("sim_ctrl_file", cfg_.sim.ctrl_file);
  }
  // The ball's weld is a separate latch, so it is recorded even when the band release is off: a
  // tennis rehearsal can hold the band and still drop the ball, or the other way round.
  if (cfg_.sim.configured) {
    const char* ball_mode = "on_engage";
    if (cfg_.sim.ball_release == HardwareConfig::Sim::BallRelease::KEY) ball_mode = "key";
    else if (cfg_.sim.ball_release == HardwareConfig::Sim::BallRelease::NEVER) ball_mode = "never";
    evidence_.SetManifestField("sim_ball_release", ball_mode);
    if (cfg_.sim.ball_release == HardwareConfig::Sim::BallRelease::KEY) {
      evidence_.SetManifestField("sim_ball_release_key",
                                  std::string(1, cfg_.sim.ball_release_key));
    }
  }
  // The manager and its six configured lane runners are built before any control thread starts.
  // Registration is construction-only; ownership remains standby until an operator request.
  ConfigurePolicyManager();
  // Recovery endpoint manifest (sim-only). The configured and actual end frame may differ
  // when early_frame is used; always log both for offline diagnosis.
  if (cfg_.sim.recovery.enabled) {
    evidence_.SetManifestField("recovery_enabled", "true");
    evidence_.SetManifestField("recovery_probed_end_frame", std::to_string(recovery_end_frame_));
    evidence_.SetManifestField("recovery_early_frame", std::to_string(recovery_early_frame_));
    evidence_.SetManifestField("recovery_blend_s", std::to_string(recovery_blend_s_));
  }
  if (native_profile_.HasDamping()) {
    evidence_.SetManifestField("native_profile_capture", native_profile_.provenance.capture_dir);
    evidence_.SetManifestField("native_profile_bag_sha256", native_profile_.provenance.bag_sha256);
    evidence_.SetManifestField("native_profile_firmware", native_profile_.provenance.firmware);
    evidence_.SetManifestField("native_profile_captured_utc", native_profile_.provenance.captured_utc);
  }
  evidence_.Event("startup", observe_only_ ? "observe_only" : "command_mode");

  // The canonical command trace is explicitly opt-in.  It attaches after ROS-free composition
  // and before the runtime builds a stamped ROS message; the sink itself has no clock fields.
  std::string canonical_trace_error;
  if (!canonical_command_trace_.ConfigureFromEnvironment(&canonical_trace_error)) {
    RCLCPP_ERROR(this->get_logger(), "canonical command trace DISABLED: %s", canonical_trace_error.c_str());
    evidence_.SetManifestField("canonical_command_trace", "disabled");
    evidence_.SetManifestField("canonical_command_trace_detail", canonical_trace_error);
  } else if (canonical_command_trace_.enabled()) {
    const char *const canonical_trace_path = std::getenv(kCanonicalCommandTracePathEnv);
    evidence_.SetManifestField("canonical_command_trace", "enabled");
    evidence_.SetManifestField("canonical_command_trace_path", canonical_trace_path != nullptr ? canonical_trace_path : "");
  } else {
    evidence_.SetManifestField("canonical_command_trace", "disabled");
  }

  if (cfg_.diagnostic_trace.enabled) {
    std::map<std::string, std::string> trace_metadata{
      {"standing_policy_path", cfg_.policy.path},
      {"standing_model_sha256", standing_policy_model_sha256_},
      {"tracking_model_sha256", tracking_policy_model_sha256_},
      {"vendor_model_sha256", vendor_policy_model_sha256_},
      {"standing_policy_contract", standing_policy_contract_json_},
      {"tracking_policy_contract", tracking_policy_contract_json_},
      {"vendor_policy_contract", vendor_policy_contract_json_},
      {"normalization", "observation is exact float32 adapter output before embedded ONNX normalization"},
      {"schema", "x2_inference_trace_v2"}
    };
    std::string trace_error;
    if (!inference_trace_.Configure(cfg_.diagnostic_trace.directory,
                                    static_cast<size_t>(cfg_.diagnostic_trace.queue_capacity), trace_metadata, &trace_error)) {
      RCLCPP_ERROR(this->get_logger(), "diagnostic inference trace DISABLED: %s", trace_error.c_str());
    } else {
      evidence_.SetManifestField("diagnostic_trace", "enabled");
      evidence_.SetManifestField("diagnostic_trace_directory", cfg_.diagnostic_trace.directory);
    }
  } else {
    evidence_.SetManifestField("diagnostic_trace", "disabled");
  }

  // --- IO ----------------------------------------------------------------------------
  rclcpp::QoS sensor_qos = rclcpp::SensorDataQoS();
  rclcpp::QoS latest_sensor_qos = sensor_qos;
  latest_sensor_qos.keep_last(1);
  CreateSubscriptions(latest_sensor_qos);
  evidence_.SetManifestField("sensor_subscription_depth", "1");
  if (arbiter_bridge_ != nullptr) {
    // Managed entry: the arbiter is the only HAL command publisher, so this process
    // constructs zero of them and hands the composed command to the bridge instead.
    // The startup assertion mirrors observe-only's: the count is stated, not assumed.
    evidence_.SetManifestField("hal_command_publishers", "0");
    evidence_.SetManifestField("arbiter_bridge", "candidate-only");
    RCLCPP_INFO(this->get_logger(),
                "[arbiter] candidate-only entry: zero HAL command publishers constructed; "
                "feedback namespace %s",
                arbiter_bridge_->HalTopicPrefix().c_str());
    evidence_.Event("arbiter_assert", "no HAL command publishers constructed");
  } else if (!observe_only_) {
    CreatePublishers(sensor_qos);
  } else {
    // Startup assertion (design section 8.5): observe-only constructs no publishers.
    RCLCPP_INFO(this->get_logger(), "[observe-only] zero command publishers constructed (assertion passed)");
    evidence_.Event("observe_only_assert", "no command publishers constructed");
  }

  // --- tennis ball estimate (Stage 2a) ------------------------------------------------
  // One factory and one manifest sink.  The block's `source:` selects the implementation - the
  // camera estimator (the default) or the motion-capture relay - and a config that omits the block
  // creates no source and no manifest field, exactly as before.  The factory owns the block's
  // manifest fields and its one console line, so the two sources cannot describe themselves
  // differently, and this function names no concrete provider.
  ball_provider_ = x2::d5::MakeBallSource(
      this, cfg_.ball_observation,
      [this](std::string key, std::string value) { evidence_.SetManifestField(key, value); });

  // --- threads -----------------------------------------------------------------------
  // Validate the only supported input before creating any joinable threads. If construction
  // fails here, member destructors can cleanly finalize tracing without std::terminate.
  if (control_input_ != "keyboard") {
    RCLCPP_ERROR(this->get_logger(), "control input '%s' is not available in this release; use keyboard",
                 control_input_.c_str());
    throw std::runtime_error("unsupported control input");
  }
  receive_debug_ = ReceiveDebug::Create(receive_diag_, cfg_.evidence.dir);
  // X2_DEBUG=1 opens the shared debug file once, before any thread starts, and prints its path
  // once.  The per-frame line is written to this file, so an
  // operator run needs no shell redirection and the console stays readable.
  if (x2::frame_timing::DebugEnabled()) {
    if (x2::frame_timing::debug_file().Open(cfg_.evidence.dir, "x2-debug")) {
      RCLCPP_INFO(this->get_logger(), "X2_DEBUG=1: frame timing -> %s",
                  x2::frame_timing::debug_file().path.c_str());
    } else {
      RCLCPP_WARN(this->get_logger(), "X2_DEBUG=1 but the debug file could not be created in %s",
                  cfg_.evidence.dir.c_str());
    }
  }
  try {
    control_thread_   = std::thread(&HardwareRuntime::ControlLoop, this);
    inference_thread_ = std::thread(&HardwareRuntime::InferenceLoop, this);
    // The managed entry keeps stdin for the Arbiter protocol, so the native keyboard
    // thread is not started; its console socket path is owned by the bridge outside the
    // constructor (the node is not fully constructed here).
    if (arbiter_bridge_ == nullptr) {
      keyboard_thread_ = std::thread(&HardwareRuntime::KeyboardLoop, this);
    }
  } catch (...) {
    StopThreads();
    throw;
  }

  PrintHelp();
}

void HardwareRuntime::RestoreTerminal()
{
  std::lock_guard<std::mutex> lock(termios_mutex_);
  if (!termios_saved_) return;
  int result;
  do {
    result = tcsetattr(STDIN_FILENO, TCSANOW, &orig_termios_);
  } while (result < 0 && errno == EINTR);
  if (result == 0) {
    termios_saved_ = false;
  } else {
    const int error = errno;
    std::fprintf(stderr, "terminal restore failed: %s (errno %d)\n", std::strerror(error), error);
  }
}

void HardwareRuntime::StopThreads()
{
  RequestStop();
  // Restore before any potentially blocking join. Keyboard setup/restore uses the
  // same mutex and cannot put the terminal back into noncanonical mode after stop.
  RestoreTerminal();
  if (control_thread_.joinable()) control_thread_.join();
  if (inference_thread_.joinable()) inference_thread_.join();
  if (keyboard_thread_.joinable()) keyboard_thread_.join();
  RestoreTerminal();  // retry a failed restore after the keyboard has stopped
  if (receive_debug_) receive_debug_->Stop();
}

void HardwareRuntime::Spin()
{
  if (receive_debug_) {
    x2_rl_deploy_controller::SpinReceiveDebug(shared_from_this(), *receive_debug_);
  } else {
    rclcpp::spin(shared_from_this());
  }
}

HardwareRuntime::~HardwareRuntime()
{
  StopThreads();
  policy_manager_.reset();
  sim_release_listener_.reset();
}

void HardwareRuntime::Shutdown()
{
  if (shutdown_done_.exchange(true)) return;
  StopThreads();
  inference_trace_.Finalize();
  if (cfg_.diagnostic_trace.enabled) {
    evidence_.SetManifestField("diagnostic_trace_status", inference_trace_.status());
    evidence_.SetManifestField("diagnostic_trace_dropped_records", std::to_string(inference_trace_.dropped_records()));
    evidence_.SetManifestField("diagnostic_trace_io_errors", std::to_string(inference_trace_.io_errors()));
    evidence_.SetManifestField("diagnostic_trace_capture_errors", std::to_string(inference_trace_.capture_errors()));
    evidence_.SetManifestField("diagnostic_trace_shutdown_timeouts", std::to_string(inference_trace_.shutdown_timeouts()));
  }
  evidence_.Finalize(safety_.latched() ? safety_.reason() : "normal_end");
  if (evidence_.enabled()) {
    const std::string write_error = evidence_.WriteError();
    if (write_error.empty()) {
      RCLCPP_INFO(this->get_logger(), "evidence written to %s", cfg_.evidence.dir.c_str());
    } else {
      RCLCPP_ERROR(this->get_logger(), "evidence incomplete: %s", write_error.c_str());
    }
  }
}
const PolicyMetadata &HardwareRuntime::ActiveMetadata() const
{
  switch (active_policy_.load()) {
    case ActivePolicy::TRACKING: return tracking_metadata_;
    case ActivePolicy::VENDOR_TRACKING: return vendor_tracking_metadata_;
    case ActivePolicy::JOINT_POSE_TRACKING: return joint_pose_metadata_;
    case ActivePolicy::STANDING: return metadata_;
    // The tennis family IS the velocity policy over a tennis layout (105 wide with `ball_pos`, 112
    // with the `ball_hist_pelvis` history), so it reads the same metadata the standing runner was
    // loaded with.
    case ActivePolicy::TENNIS: return metadata_;
  }
  return metadata_;
}

double HardwareRuntime::ActiveGainMultiplier() const
{
  if (active_policy_.load() == ActivePolicy::JOINT_POSE_TRACKING) {
    // A named bundle whose own contract supplies the gains.
    return selected_policy_spec_.effective_gain_multiplier;
  }
  if (active_policy_.load() == ActivePolicy::TENNIS) {
    // The tennis family is the velocity policy with the ball term: it takes the velocity gain
    // source, so a named selection cannot silently replace the block's commissioning multiplier.
    return cfg_.policy.gain_multiplier;
  }
  return ResolveRuntimeGainMultiplier(named_policy_mode_, static_cast<int>(active_policy_.load()),
                                      cfg_.policy.gain_multiplier,
                                      selected_policy_spec_.effective_gain_multiplier,
                                      cfg_.vendor_tracking.gain_multiplier);
}

bool HardwareRuntime::ActiveIsMotionPolicy() const
{
  return active_policy_.load() == ActivePolicy::TRACKING ||
         active_policy_.load() == ActivePolicy::VENDOR_TRACKING ||
         active_policy_.load() == ActivePolicy::JOINT_POSE_TRACKING;
}

void HardwareRuntime::TickManager()
{
  if (policy_manager_ == nullptr) return;
  const Tick tick = policy_manager_tick_.load(std::memory_order_acquire);
  std::lock_guard<std::mutex> lock(policy_manager_mutex_);
  // The synchronous manager runs every runner engine inside this call, so the measured duration
  // is the owner-budget cost the evidence must report. A handover tick can contain two runner
  // inferences (successor then predecessor); the previous build hardcoded this field to zero.
  const long long tick_start_us = NowUs();
  const TickResult result = policy_manager_->Tick(tick);
  const double tick_ms = static_cast<double>(NowUs() - tick_start_us) / 1000.0;
  if (result.command_accepted) {
    const std::string owner = policy_manager_->owner();
    ActivePolicy policy = ActivePolicy::STANDING;
    if (PolicyFamilyIdFromOwner(owner) == PolicyFamilyId::TRACKING) policy = ActivePolicy::TRACKING;
    else if (PolicyFamilyIdFromOwner(owner) == PolicyFamilyId::VENDOR_TRACKING) policy = ActivePolicy::VENDOR_TRACKING;
    else if (PolicyFamilyIdFromOwner(owner) == PolicyFamilyId::JOINT_POSE_TRACKING) policy = ActivePolicy::JOINT_POSE_TRACKING;
    else if (PolicyFamilyIdFromOwner(owner) == PolicyFamilyId::TENNIS) policy = ActivePolicy::TENNIS;
    // Coherent evidence record: the owner is selected POST-tick (ownership is already committed),
    // and identity, generation, observation, accepted raw action, sequence and manager duration
    // are taken together from this one tick. A handover tick therefore records the successor's
    // own input and generation, never the predecessor's observation with the successor's action.
    const Generation generation = policy_manager_->generation();
    const std::vector<double> raw_action = OwnerAcceptedRawAction(owner);
    const long long sequence = inference_seq_ + 1;
    ManagerEvidenceBundle evidence;
    {
      std::lock_guard<std::mutex> elock(manager_evidence_mutex_);
      evidence = ResolveManagerEvidenceBundle(manager_evidence_cache_, owner, named_policy_mode_,
                                              selected_policy_spec_.name,
                                              static_cast<long long>(generation), raw_action,
                                              sequence, tick_ms);
    }
    std::lock_guard<std::mutex> inference_lock(inference_mutex_);
    latest_inference_.policy = policy;
    latest_inference_.engagement_generation = generation;
    latest_inference_.created_us = NowUs();
    latest_inference_.inference_ms = tick_ms;
    latest_inference_.seq = ++inference_seq_;
    latest_inference_.evidence = std::move(evidence);
    latest_inference_.valid = true;
  }
  if (result.ownership_transferred) {
    RCLCPP_INFO(this->get_logger(), "[manager] ownership transferred: owner=%s generation=%lld",
                policy_manager_->owner().c_str(),
                static_cast<long long>(policy_manager_->generation()));
  }
  if (policy_manager_->latched() && !safety_.latched()) {
    EnterLatchedDamping("policy_manager", result.refusal.empty() ? "manager latched" : result.refusal);
  }
  SyncActivePolicyFromManager();
}

bool HardwareRuntime::PublishManagerCommand(const PublishedCommand& command)
{
  std::map<std::string, double> position;
  std::map<std::string, double> stiffness;
  std::map<std::string, double> damping;
  for (const JointCommand& joint : command.joints) {
    position[joint.name] = joint.position;
    stiffness[joint.name] = joint.stiffness;
    damping[joint.name] = joint.damping;
  }
  if (position.empty()) return false;
  PublishGroupCommands(position, stiffness, damping);
  return true;
}

bool HardwareRuntime::RequestManagerOwnership(const std::string& runner_id,
                                              ActivePolicy policy,
                                              std::string* error)
{
  if (policy_manager_ == nullptr) {
    if (error != nullptr) *error = "policy manager is not configured";
    return false;
  }
  if (policy == ActivePolicy::TENNIS) {
    // Engagement check requested for the capture-time conversion: the ring is fed by the 50 Hz
    // loop from process start, so a fill of 0 or an age older than one tick at this request is a
    // wiring defect, not an operator condition.  One line per tennis request.
    const long long newest_stamp_us = joint_history_.newest_stamp_us();
    const long long now_ros_us = this->now().nanoseconds() / 1000;
    char text[160];
    std::snprintf(text, sizeof(text), "fill=%zu/%zu span_ms=%.1f newest_age_ms=%.1f",
                  joint_history_.size(), x2::JointHistory::kCapacity,
                  static_cast<double>(joint_history_.span_us()) / 1000.0,
                  newest_stamp_us > 0
                      ? static_cast<double>(now_ros_us - newest_stamp_us) / 1000.0
                      : -1.0);
    evidence_.Event("tennis_engage_joint_ring", text);
  }
  std::lock_guard<std::mutex> lock(policy_manager_mutex_);
  std::string local_error;
  if (!policy_manager_->Reengage(runner_id, &local_error)) {
    if (error != nullptr) *error = local_error;
    return false;
  }
  if (!policy_manager_->Warm(runner_id, &local_error)) {
    if (error != nullptr) *error = local_error;
    return false;
  }
  if (error != nullptr) error->clear();
  return true;
}

void HardwareRuntime::SyncActivePolicyFromManager()
{
  if (policy_manager_ == nullptr) return;
  const std::string owner = policy_manager_->owner();
  if (owner == policy_family_owner::kStandingPolicy) active_policy_.store(ActivePolicy::STANDING);
  else if (PolicyFamilyIdFromOwner(owner) == PolicyFamilyId::TRACKING) active_policy_.store(ActivePolicy::TRACKING);
  else if (PolicyFamilyIdFromOwner(owner) == PolicyFamilyId::VENDOR_TRACKING) active_policy_.store(ActivePolicy::VENDOR_TRACKING);
  else if (PolicyFamilyIdFromOwner(owner) == PolicyFamilyId::JOINT_POSE_TRACKING) active_policy_.store(ActivePolicy::JOINT_POSE_TRACKING);
  else if (PolicyFamilyIdFromOwner(owner) == PolicyFamilyId::TENNIS) active_policy_.store(ActivePolicy::TENNIS);
  if (!owner.empty()) engagement_generation_.store(policy_manager_->generation());
}

void HardwareRuntime::InferenceLoop()
{
  if (receive_debug_) receive_debug_->Mark(ReceiveDebug::Inference, ReceiveDebug::Cycle);
  const double period_s = 1.0 / static_cast<double>(cfg_.command.inference_hz);
  while (running_ && rclcpp::ok()) {
    // This iteration's own deadline, set here and nowhere else: a late tick starts late instead of
    // chasing a date it missed.
    const x2::frame_timing::CycleDeadline cycle_deadline(period_s);
    // Frame timing: Begin() clears the stage accumulators and opens the first interval.  Every
    // stage below is a clock read plus an accumulate.  Nothing is printed between the marks; the
    // one summary line is written at the END of this frame, so its cost cannot land inside a
    // measured interval, and it is charged to the next frame's unaccounted time.
    x2::frame_timing::frame().Begin();
    policy_manager_tick_.fetch_add(1, std::memory_order_acq_rel);
    if (receive_debug_) receive_debug_->Mark(ReceiveDebug::Inference, ReceiveDebug::Cycle);
    x2::frame_timing::frame().Mark(x2::frame_timing::kService);
    // The measured-joint ring: one board copy per 50 Hz tick, at the top of the observation feed
    // and before any mode or lane branch, so it is full before an operator can engage.
    FeedJointHistory();
    // This tick's evidence cache: an entry is valid only for the tick that wrote it, so a missing
    // input can never be filled from a previous tick or another lane.
    {
      std::lock_guard<std::mutex> elock(manager_evidence_mutex_);
      manager_evidence_cache_.Clear();
    }
    std::string observation_error;
    (void)FeedManagerObservations(&observation_error);
    if (!observation_error.empty() && mode_ != Mode::DAMPING && mode_ != Mode::OBSERVE_ONLY) {
      static long long last_observation_warning_ms = -1;
      const long long now_ms = NowUs() / 1000LL;
      if (last_observation_warning_ms < 0 || now_ms - last_observation_warning_ms > 2000) {
        last_observation_warning_ms = now_ms;
        RCLCPP_WARN(this->get_logger(), "manager observation not ready: %s", observation_error.c_str());
      }
    }
    x2::frame_timing::frame().Mark(x2::frame_timing::kFeed);
    TickManager();
    x2::frame_timing::frame().Mark(x2::frame_timing::kManagerAfter);
    x2::frame_timing::frame().Mark(x2::frame_timing::kPost);

    // Frame end.  All stages are already measured, so the single summary line is emitted here.
    // X2_DEBUG=1 writes one line per frame to the debug file.  The older X2_FRAME_TIMING=1 path
    // still prints to stdout, and X2_FRAME_TIMING_EVERY=N still thins that stdout stream.  Either
    // way the write cost is reported as prev_print_ms on the next line, never inside a stage.
    static const bool legacy_stdout = []() {
      const char* value = std::getenv("X2_FRAME_TIMING");
      return value != nullptr && value[0] != '\0' && value[0] != '0';
    }();
    static const unsigned long long legacy_every = []() {
      const char* value = std::getenv("X2_FRAME_TIMING_EVERY");
      const long long parsed = (value == nullptr) ? 1 : std::atoll(value);
      return parsed > 0 ? static_cast<unsigned long long>(parsed) : 1ULL;
    }();
    static unsigned long long stdout_records = 0;
    static unsigned long long stdout_since_flush = 0;
    {
      x2::frame_timing::Frame& frame_timing = x2::frame_timing::frame();
      x2::frame_timing::DebugFile& debug = x2::frame_timing::debug_file();
      const bool debug_on = x2::frame_timing::DebugEnabled() && debug.Writable();
      const bool want_line = debug_on || (legacy_stdout && stdout_records < 40000ULL &&
                                          (frame_timing.frame_index % legacy_every) == 0);
      if (want_line) {
        const double period_ms = frame_timing.PeriodMs();
        const double work_ms = frame_timing.WorkMs();
        const long long write_begin_us = x2::frame_timing::NowUs();
        char line[768];
        const int length = std::snprintf(
            line, sizeof(line),
            "[frame] i=%llu owner=%s period_ms=%.3f work_ms=%.3f unacc_ms=%.3f "
            "service=%.3f feed=%.3f mgr_enter=%.3f mgr_settick=%.3f mgr_succ=%.3f "
            "mgr_owner=%.3f mgr_tail=%.3f mgr_after=%.3f post=%.3f prev_print_ms=%.3f\n",
            frame_timing.frame_index,
            policy_manager_ ? policy_manager_->owner().c_str() : "-", period_ms, work_ms,
            period_ms - work_ms, frame_timing.ms[x2::frame_timing::kService],
            frame_timing.ms[x2::frame_timing::kFeed],
            frame_timing.ms[x2::frame_timing::kManagerEnter],
            frame_timing.ms[x2::frame_timing::kManagerSetTick],
            frame_timing.ms[x2::frame_timing::kManagerSuccessor],
            frame_timing.ms[x2::frame_timing::kManagerOwner],
            frame_timing.ms[x2::frame_timing::kManagerTail],
            frame_timing.ms[x2::frame_timing::kManagerAfter],
            frame_timing.ms[x2::frame_timing::kPost], frame_timing.previous_print_ms);
        if (debug_on) {
          debug.Write(line, length);
        } else {
          std::fwrite(line, 1, static_cast<size_t>(length), stdout);
          ++stdout_records;
          if (++stdout_since_flush >= 25ULL) {
            stdout_since_flush = 0;
            std::fflush(stdout);
          }
        }
        frame_timing.previous_print_ms =
            static_cast<double>(x2::frame_timing::NowUs() - write_begin_us) / 1000.0;
      }

    }
  }
}

double HardwareRuntime::latest_result_ms()
{
  std::lock_guard<std::mutex> lock(inference_mutex_);
  return latest_inference_.inference_ms;
}

void HardwareRuntime::EnterLatchedDamping(const std::string &reason, const std::string &detail)
{
  safety_.Latch(reason, detail);
  evidence_.Event("latch", reason + ": " + detail);
  mode_ = Mode::LATCHED_DAMPING;
}

void HardwareRuntime::PublishDamping()
{
  if (observe_only_ || group_pubs_.empty()) return;
  std::map<std::string, double> position, stiffness, damping;
  for (const auto &name : metadata_joints_) {
    position[name] = 0.0;
    // Measured profile when available: per-joint Kp (0 in the vendor command) and Kd, which is
    // the vendor's own DAMPING_DEFAULT command. Otherwise the uniform constants fallback.
    stiffness[name] = damping_stiffness_.count(name) ? damping_stiffness_.at(name) : cfg_.damping.stiffness;
    damping[name]   = damping_gains_.count(name) ? damping_gains_.at(name) : cfg_.damping.damping;
  }
  PublishGroupCommands(position, stiffness, damping);
}

void HardwareRuntime::PublishGroupCommands(const std::map<std::string, double> &position,
                                           const std::map<std::string, double> &stiffness,
                                           const std::map<std::string, double> &damping)
{
  // Locked joints are commanded in damping only.  This is the single funnel every lane publishes
  // through, so the rule holds for RL, JOINT_DEFAULT and the latch, and a caller cannot bypass it.
  std::map<std::string, double> locked_position = position;
  std::map<std::string, double> locked_stiffness = stiffness;
  std::map<std::string, double> locked_damping = damping;
  ApplyJointLock(cfg_.joint_lock.angle, &locked_position, &locked_stiffness, &locked_damping);
  // The actuator torque ceiling, applied to the position target because position is the only
  // channel this controller owns: the training plant clamps every actuator to its effort limit on
  // every physics step and the HAL clamps nothing.  It runs after the lock, so a locked joint
  // (stiffness 0) is skipped, and before composition, so the composed and traced target is the one
  // the actuator receives.  One board copy serves every joint.
  {
    SensorBoard torque_board;
    CopySensorBoard(&torque_board);
    ApplyTorqueLimit(cfg_.torque_limit.limit_nm, torque_board.joints, &locked_position,
                     locked_stiffness, locked_damping);
  }
  // Compose the full robot-model command without ROS.  The composer owns dispatch order,
  // metadata order and omitted-joint fallback; this method retains the stamp, message build,
  // publish call and last-published state updates.
  std::map<std::string, std::vector<std::string>> group_names_by_name;
  for (size_t g = 0; g < group_order_.size(); ++g) {
    group_names_by_name[group_order_[g]] = group_names_[g];
  }
  const CommandComposition composition = ComposeCommandGroups(
      group_names_by_name, locked_position, locked_stiffness, locked_damping, last_published_position_,
      last_published_stiffness_, last_published_damping_);
  std::string canonical_trace_error;
  if (!canonical_command_trace_.Record(composition, &canonical_trace_error)) {
    RCLCPP_ERROR(this->get_logger(), "canonical command trace write failed: %s", canonical_trace_error.c_str());
  }

  if (arbiter_bridge_ != nullptr) {
    // Managed entry: the exact composed command the native loop would publish to HAL
    // becomes the Arbiter candidate frame. No HAL publisher exists in this mode. The
    // last-published bookkeeping still runs so the next composition's omitted-joint
    // fallback and the blend anchors see the same values the native path would.
    arbiter_bridge_->PublishComposed(composition);
    for (const ComposedGroupCommand &composed_group : composition.groups) {
      for (const ComposedJointCommand &composed : composed_group.joints) {
        last_published_position_[composed.name]  = composed.position;
        last_published_stiffness_[composed.name] = composed.stiffness;
        last_published_damping_[composed.name]   = composed.damping;
      }
    }
    last_target_position_ = position;
    have_published_ = true;
    return;
  }

  for (const ComposedGroupCommand &composed_group : composition.groups) {
    auto it = group_pubs_.find(composed_group.name);
    if (it == group_pubs_.end()) continue;
    aimdk_msgs::msg::JointCommandArray msg;
    msg.header.stamp = this->now();
    for (const ComposedJointCommand &composed : composed_group.joints) {
      aimdk_msgs::msg::JointCommand cmd;
      cmd.name      = composed.name;
      cmd.position  = composed.position;
      cmd.velocity  = composed.velocity;
      cmd.effort    = composed.effort;
      cmd.stiffness = composed.stiffness;
      cmd.damping   = composed.damping;
      msg.joints.push_back(cmd);
    }
    if (!msg.joints.empty()) {
      it->second->publish(msg);
      for (const auto &cmd : msg.joints) {
        last_published_position_[cmd.name]  = cmd.position;
        last_published_stiffness_[cmd.name] = cmd.stiffness;
        last_published_damping_[cmd.name]   = cmd.damping;
      }
    }
  }
  last_target_position_ = position;
  have_published_ = true;
}

void HardwareRuntime::ControlLoop()
{
  if (receive_debug_) receive_debug_->Mark(ReceiveDebug::Control, ReceiveDebug::Cycle);
  const auto period = std::chrono::duration<double>(1.0 / static_cast<double>(cfg_.command.publish_hz));

  while (running_ && rclcpp::ok()) {
    // One command period, measured from THIS cycle's start: no deadline outlives the iteration, so
    // a long cycle (a blocked publish, say) cannot leave debt that fires later cycles back to back.
    const x2::frame_timing::CycleDeadline cycle_deadline(period.count());
    const long long now_us  = NowUs();
    const long long now_ms  = now_us / 1000LL;
    const double    dt_s    = std::chrono::duration<double>(period).count();
    ++control_cycles_;
    if (receive_debug_) receive_debug_->Mark(ReceiveDebug::Control, ReceiveDebug::Cycle);

    // Receive-path diagnostics.  Capture and emission are separate: CaptureReceiveDiagnostics
    // copies the fixed array and samples both clocks at that instant, while
    // EmitReceiveDiagnostics formats and writes.  The latch record is captured in this loop at
    // its own point and emitted only after the first damping dispatch.
    bool            latch_snapshot_pending = false;
    ReceiveSnapshot latch_snapshot;

    // Bounded 1 Hz evidence, in every mode and before every `continue` in this loop.
    if (now_us - last_receive_diag_us_ >= kReceiveDiagPeriodUs) {
      last_receive_diag_us_ = now_us;
      EmitReceiveDiagnostics(CaptureReceiveDiagnostics(), /*at_latch=*/false);
    }
    // Measured root state (Stage A) and the tennis ball estimate (Stage 2a): evidence only, at
    // most one line per second each, and in EVERY mode - the observe-only branch below continues
    // before the loop tail, and an observe-only run is how the operator checks the ball estimate.
    RecordBoundedEvidence(now_us);
    // Fallback latch capture for a latch raised OUTSIDE this loop (the inference or keyboard
    // thread): sample the receive path here and emit it after the damping dispatch below.  The
    // snapshot's own now_mono_us names the sampled instant; the emission is later, and
    // emit_lag_us states by how much.  A sensor latch raised inside this loop is captured at
    // its own point, so this fallback does not run for it.
    if (safety_.latched() && !receive_diag_latch_logged_) {
      receive_diag_latch_logged_ = true;
      latch_snapshot = CaptureReceiveDiagnostics();
      latch_snapshot_pending = true;
    }

    // Loop-gap watchdog: a single scheduling gap above the threshold latches.
    if (!safety_.CheckLoopGap(now_ms, CommandingMode(mode_.load()))) {
      PublishDamping();
      // The stop is already dispatched; only now may the latch record be written.
      if (latch_snapshot_pending) EmitReceiveDiagnostics(latch_snapshot, /*at_latch=*/true);
      continue;
    }

    // Mode transitions in evidence.
    if (mode_ != mode_last_) {
      evidence_.Event("mode", ModeName(mode_.load()));
      mode_last_ = mode_.load();
    }

    // Watchdogs.
    const bool commanding = CommandingMode(mode_.load());
    const bool latched_before_sensors = safety_.latched();
    safety_.CheckSensors(now_ms, commanding);
    // A sensor latch raised by the call above is captured HERE, in the same iteration and before
    // the tilt read below copies the pelvis IMU stream, so the record shows the receive path at the latch
    // instant rather than after a later commit.  The capture is cheap: nothing is formatted or
    // written until the deferred emission after the damping dispatch.
    if (!latched_before_sensors && safety_.latched() && !receive_diag_latch_logged_) {
      receive_diag_latch_logged_ = true;
      latch_snapshot = CaptureReceiveDiagnostics();
      latch_snapshot_pending = true;
    }
    safety_.CheckJoy(now_ms, control_input_ == "ps5" && commanding);
    // Pelvis tilt (fall) watchdog. Source: /aima/hal/imu/torso/state — despite its
    // name this is the PELVIS-mount IMU on both hardware and sim (the sim's pelvis
    // sensor group imu_0 is real and valid at 500 Hz). The chest topic must never
    // feed this watchdog: on hardware it is the upper-torso mount, which legitimately
    // tilts far during arm motions (tennis swings), and in sim it is unusable (no
    // imu_1 sensors in the vendor model; see SIM_TORSO_IMU.md). Mark every cycle
    // under a short lock, compute outside. RL modes only can latch (JD covers
    // rigging/placement).
    {
      // Narrow copy of the pelvis IMU stream only: this runs at 500 Hz, so it must not copy the
      // joint streams (one shared lock used to make it wait behind them, and them behind it).
      const SensorImu imu = CopyTorsoImu();
      const bool   has_imu = imu.has;
      double       quat[4] = {imu.quat[0], imu.quat[1], imu.quat[2], imu.quat[3]};
      if (has_imu) {
        const double tilt_deg = TiltFromQuat(quat[0], quat[1], quat[2], quat[3]);
        if (tilt_deg >= 0.0) safety_.MarkTilt(tilt_deg, now_ms);
      }
      const bool rl_active = (mode_ == Mode::RL_BLEND || mode_ == Mode::RL_ACTIVE);
      safety_.CheckTilt(now_ms, rl_active);
    }
    // Non-critical (upper-body) staleness is report-only: emit an evidence event when the stale
    // SET changes, so the operator knows the arm is dark but the watchdog has not latched (and
    // will not drop the robot).  The comparison uses group NAMES only: StaleNonCriticalGroups
    // returns a growing age for an unchanged stale set, so comparing the ages would write one
    // event per control cycle.  The measured ages still appear in the event detail, at each
    // transition.  The transition back to an empty set is reported too, otherwise the last
    // stale report would stay the newest word in the evidence after the upper body recovered.
    {
      const auto stale_noncritical = safety_.StaleNonCriticalGroups(now_ms);
      std::vector<std::string> stale_names;
      stale_names.reserve(stale_noncritical.size());
      for (const auto &entry : stale_noncritical) stale_names.push_back(entry.first);
      if (stale_names != last_stale_noncritical_groups_) {
        last_stale_noncritical_groups_ = stale_names;
        if (stale_names.empty()) {
          evidence_.Event("sensor_stale_clear", "no non-critical group is stale");
        } else {
          std::string stale_detail;
          for (const auto &[group, age_ms] : stale_noncritical) {
            if (!stale_detail.empty()) stale_detail += ", ";
            stale_detail += group + " silent for " + std::to_string(age_ms) + " ms";
          }
          evidence_.Event("sensor_stale_report", stale_detail + " (non-critical: no latch)");
        }
      }
    }
    if (safety_.latched()) {
      // Watchdog latches (sensor/action/loop-gap/joy/tilt) latch without going through
      // EnterLatchedDamping, so they left no evidence event — the manifest stop_reason
      // was the only trace. Record it once here, at the source.
      if (mode_ != Mode::LATCHED_DAMPING) {
        evidence_.Event("latch", safety_.reason() + ": " + safety_.detail());
        mode_ = Mode::LATCHED_DAMPING;
      }
      PublishDamping();
      // Only now, after the first damping dispatch, is the latch receive-path record written.
      if (latch_snapshot_pending) EmitReceiveDiagnostics(latch_snapshot, /*at_latch=*/true);
      continue;
    }

    // The manager owns the 50 Hz command source. The 500 Hz loop only reads its immutable
    // snapshot and composes the already accepted full-model command. No runner or manager lock
    // is taken on this path.
    if (mode_ == Mode::OBSERVE_ONLY) {
      // Observe-only has no command publishers and therefore never publishes a fabricated hold.
      continue;
    }

    switch (mode_.load()) {
      case Mode::DAMPING:
      case Mode::LATCHED_DAMPING:
        PublishDamping();
        break;
      case Mode::JOINT_DEFAULT_TRANSITION:
      case Mode::JOINT_DEFAULT_HOLD: {
        Eigen::VectorXd measured = Eigen::VectorXd::Zero(metadata_.joint_names.size());
        {
          JointSample sample;  // per-name copies: each from its own group's stream and lock
          for (size_t i = 0; i < metadata_.joint_names.size(); ++i) {
            if (CopyJoint(metadata_.joint_names[i], &sample)) {
              measured(static_cast<Eigen::Index>(i)) = sample.position;
            }
          }
        }
        std::string hold_error;
        if (joint_default_runner_ == nullptr ||
            !joint_default_runner_->AdvanceControlStep(measured, dt_s, &hold_error)) {
          EnterLatchedDamping("joint_default_failure", hold_error);
          PublishDamping();
          break;
        }
        PublishedCommand command;
        if (policy_manager_ != nullptr && policy_manager_->ReadPublishable(&command) &&
            command.tag.runner == policy_family_owner::kJointDefault) {
          PublishManagerCommand(command);
        } else {
          PublishDamping();
        }
        if (mode_ == Mode::JOINT_DEFAULT_TRANSITION && joint_default_runner_->joint_default_complete()) {
          mode_ = Mode::JOINT_DEFAULT_HOLD;
          jd_complete_us_ = now_us;
          evidence_.Event("joint_default_complete", "manager-owned JOINT_DEFAULT trajectory complete");
          RCLCPP_INFO(this->get_logger(),
                      "[JOINT_DEFAULT] trajectory complete. Verify the posture, then press 'a' then '3' to engage the standing policy.");
        }
        break;
      }
      case Mode::RL_BLEND:
      case Mode::RL_ACTIVE: {
        PublishedCommand command;
        const bool publishable = policy_manager_ != nullptr && policy_manager_->ReadPublishable(&command);
        // G5 unit repair.  This call used to be four owner branches that all passed
        // `now_ms / 1000LL`, while MarkAction stores monotonic MILLISECONDS.  The watchdog then
        // compared a seconds value against a milliseconds value, so the age
        // `now_ms/1000 - last_action_ms` was a large NEGATIVE number and the 100 ms limit could
        // never be exceeded: the action watchdog was dead in every RL mode after the first
        // accepted action.  It takes the same monotonic-millisecond `now_ms` as every other
        // watchdog in this loop.  The typed value keeps the unit visible at the call site.
        safety_.CheckAction(safety_time::MonotonicTimeMs(now_ms), true);
        if (!publishable) {
          PublishDamping();
          break;
        }
        PublishManagerCommand(command);
        if (sim_configured_) SimUpdateSettle();
        if (mode_ == Mode::RL_BLEND && publishable && command.tag.runner != policy_family_owner::kJointDefault) {
          mode_ = Mode::RL_ACTIVE;
        }

        // Recovery remains an explicit manager request. The predecessor continues to own the
        // command until the standing successor passes the manager output path.
        if (!recovery_triggered_.load()) {
          const ActivePolicy active = active_policy_.load();
          if (active == ActivePolicy::TRACKING && RecoveryHandoverReady()) {
            (void)ExecuteRecoveryHandover();
          }
        }
        break;
      }
      default:
        PublishDamping();
        break;
    }

    // Evidence for command runs: the ring holds 2500 samples, so recording at the policy
    // interval gives a ~50 s window. Without this a commanded run would leave no trace.
    const long long evidence_us = NowUs();
    if (evidence_us - last_evidence_us_ >= 20000) {
      last_evidence_us_ = evidence_us;
      RecordSample(safety_.WorstSensorAgeUs(now_ms));
    }
  }
}
