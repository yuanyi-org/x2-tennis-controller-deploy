// x2_tennis_arbiter_service: the Arbiter candidate-only entry.
//
// Usage: x2_tennis_arbiter_service --sim|--real SESSION CONTROL_TOPIC [CONFIG]
//
// Reuses the whole HardwareRuntime business core behind a RuntimeBridge (no HAL command
// publishers, no Develop_MC request, feedback namespace from --sim/--real) and drives the
// Arbiter stdio lifecycle from this file's protocol thread. The original business surfaces
// stay reachable through the managed console socket (same key handlers as the native
// keyboard); stdin belongs to the Arbiter protocol. See docs/arbiter-adapter.html.

#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "adapter/stdio_lifecycle.hpp"
#include "arbiter_runtime_bridge.h"
#include "x2_rl_deploy_controller/hardware_config.h"
#include "x2_rl_deploy_controller/hardware_runtime.h"
#include "x2_rl_deploy_controller/policy_family_owner.h"

namespace {

using x2::arbiter::ArbiterRuntimeBridge;
using x2_service_adapter::Event;
using x2_service_adapter::EventKind;
using x2_service_adapter::Lifecycle;
using x2_service_adapter::Phase;

std::atomic<bool> g_stop_requested{false};
// Set once the bridge exists; the signal handler stores into it directly so
// candidate publication halts at the next publish attempt (atomic store is
// async-signal-safe; the bridge outlives every handled signal).
std::atomic<bool> *g_cancel_flag = nullptr;

void OnSignal(int)
{
  g_stop_requested.store(true);
  if (g_cancel_flag != nullptr) g_cancel_flag->store(true, std::memory_order_relaxed);
}

long long NowUs()
{
  return std::chrono::duration_cast<std::chrono::microseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

std::string EnvOrDefault(const char *name, const std::string &fallback)
{
  const char *value = std::getenv(name);
  return (value != nullptr && value[0] != '\0') ? std::string(value) : fallback;
}

/// The one direct-takeover entry this service has verified: the standing lane (the
/// 'a'+'3' business policy over the completed JOINT_DEFAULT hold), reachable from a
/// standing robot held by the arbiter's local Tracking relaxed_stand.
constexpr const char kEntryPolicy[] = "Stand";

// Preparation sub-state after a Prepare event (driven by the protocol thread only).
enum class PrepState {
  kIdle,           // no preparation in flight
  kWaitSensors,    // preparing: waiting for live feedback before engaging the business
  kJointDefault,   // JOINT_DEFAULT trajectory running (the operator's '2' step)
  kStandingBlend,  // standing policy engaged, blend running (mode RL_BLEND)
  kSwitchStanding, // a previous business policy owns the loop; switching back to standing
  kVerify,         // standing active: waiting for a fresh action + first candidate
  kPreparedDone,   // ready-to-takeover already sent for this generation
};

// Release sub-state after a PrepareRelease event.
enum class ReleaseState {
  kNone,
  kSwitchStanding,  // another policy owns the loop; switching back to the safe policy
  kWaitNewAction,   // standing owns the loop; waiting for a post-closure action + stillness
};

class ManagedEntry {
 public:
  ManagedEntry(int protocol_fd, bool sim_target, std::string session,
               std::string control_topic, std::string config_path)
      : lifecycle_(STDIN_FILENO, protocol_fd), sim_target_(sim_target),
        session_(std::move(session)), control_topic_(std::move(control_topic)),
        config_path_(std::move(config_path)) {}

  int Run();

 private:
  // --- protocol thread (the only thread that touches lifecycle_) ---------------------
  void HandleEventLocked(const Event &event);
  void DriveProtocol();
  void BeginPrepareLocked();
  void DrivePrepare();
  void DriveRelease();
  void DriveFailureWatch();
  bool StandingOwnsLoop() const;
  bool FreshActionWithin(long long max_age_us) const;
  /// True iff the newest candidate ACTUALLY handed to the publisher belongs to
  /// `generation` and its ORIGINAL action stamp is within `max_age_us` of now:
  /// the readiness gate for ready-to-takeover / activation confirmation. Never
  /// satisfied by a fresh accepted-but-unpublished action or a frozen stamp.
  bool PublishedFreshFor(uint64_t generation, long long max_age_us) const;
  void FailOnce(const std::string &code, const std::string &detail);
  void ConsoleByteLocked(char ch);
  void DoShutdownCleanup();

  Lifecycle lifecycle_;
  const bool sim_target_;
  const std::string session_;
  const std::string control_topic_;
  const std::string config_path_;

  std::mutex gate_mutex_;  // closes the business gate against the console byte path
  std::shared_ptr<ArbiterRuntimeBridge> bridge_;
  std::shared_ptr<HardwareRuntime> runtime_;

  PrepState prep_{PrepState::kIdle};
  ReleaseState release_{ReleaseState::kNone};
  long long release_close_action_us_{0};
  long long switch_retry_us_{0};
  bool fail_sent_{false};
  bool shutdown_cleanup_done_{false};
  bool exit_now_{false};
};

bool ManagedEntry::StandingOwnsLoop() const
{
  return runtime_ != nullptr && runtime_->CurrentMode() == HardwareRuntime::Mode::RL_ACTIVE &&
         runtime_->PolicyOwner() == policy_family_owner::kStandingPolicy;
}

bool ManagedEntry::FreshActionWithin(long long max_age_us) const
{
  const long long accepted = runtime_ != nullptr ? runtime_->LatestAcceptedActionUs() : 0;
  return accepted > 0 && NowUs() - accepted <= max_age_us;
}

bool ManagedEntry::PublishedFreshFor(uint64_t generation, long long max_age_us) const
{
  if (bridge_ == nullptr) return false;
  return bridge_->published_gate().ReadyFor(generation, NowUs(), max_age_us);
}

void ManagedEntry::FailOnce(const std::string &code, const std::string &detail)
{
  if (fail_sent_) return;
  const Phase phase = lifecycle_.phase();
  if (phase == Phase::Idle || phase == Phase::Exiting || phase == Phase::Failed) return;
  fail_sent_ = true;
  prep_ = PrepState::kIdle;
  release_ = ReleaseState::kNone;
  if (bridge_ != nullptr) bridge_->EndOutput();
  lifecycle_.fail(code, detail);
  std::fprintf(stderr, "[arbiter] failure reported: %s (%s)\n", code.c_str(), detail.c_str());
}

void ManagedEntry::ConsoleByteLocked(char ch)
{
  // The console admission point: gate check AND dispatch under one lock, so a
  // prepare-release that poll() already acknowledged can never race a queued key.
  std::lock_guard<std::mutex> lock(gate_mutex_);
  if (!lifecycle_.businessAllowed() || runtime_ == nullptr) return;
  runtime_->ManagedConsoleByte(ch);
}

void ManagedEntry::BeginPrepareLocked()
{
  release_ = ReleaseState::kNone;
  fail_sent_ = false;
  bridge_->BeginGeneration(lifecycle_.generation());
  const HardwareRuntime::Mode mode = runtime_->CurrentMode();
  if (StandingOwnsLoop()) {
    prep_ = PrepState::kVerify;  // re-prepare of the same entry on a live standing loop
  } else if (mode == HardwareRuntime::Mode::RL_ACTIVE ||
             mode == HardwareRuntime::Mode::RL_BLEND) {
    prep_ = PrepState::kSwitchStanding;  // business ended on another policy
  } else if (mode == HardwareRuntime::Mode::JOINT_DEFAULT_HOLD &&
             runtime_->JointDefaultComplete()) {
    prep_ = PrepState::kStandingBlend;
    runtime_->ArbiterRequestStandingPolicy();
  } else {
    // Fresh process (DAMPING): run the operator's own sequence. The JOINT_DEFAULT
    // trajectory starts from the MEASURED pose, so it reflects the robot's real state;
    // it is only requested once live feedback exists (kWaitSensors).
    prep_ = PrepState::kWaitSensors;
  }
}

void ManagedEntry::HandleEventLocked(const Event &event)
{
  switch (event.kind) {
    case EventKind::Prepare:
      if (event.entry_policy != kEntryPolicy) {
        lifecycle_.fail("unsupported-entry-policy", "Stand-only");
        return;
      }
      BeginPrepareLocked();
      return;
    case EventKind::Activate:
      // Re-verify the entry conditions before confirming activation: a latch or a dead
      // action stream must not be confirmed from a stale preparation.
      if (runtime_->SafetyLatched()) {
        FailOnce("activation-invalidated", runtime_->SafetyLatchWord());
        return;
      }
      if (!StandingOwnsLoop() ||
          !PublishedFreshFor(lifecycle_.generation(), 100000)) {
        FailOnce("activation-invalidated", "candidate-not-fresh");
        return;
      }
      lifecycle_.sourceActive();
      return;
    case EventKind::TakeoverComplete:
      if (runtime_->SafetyLatched()) {
        FailOnce("takeover-invalidated", runtime_->SafetyLatchWord());
        return;
      }
      if (!PublishedFreshFor(lifecycle_.generation(), 100000)) {
        FailOnce("takeover-invalidated", "candidate-not-fresh");
        return;
      }
      lifecycle_.businessReady();  // the console gate opens with this phase
      return;
    case EventKind::PrepareRelease:
      // poll() already answered `working` and closed the business gate (phase Release*
      // before this handler runs). Drop any unexecuted console arming under the same
      // lock, then record the action watermark a fresh post-closure action must beat.
      runtime_->ResetConsolePending();
      release_close_action_us_ = std::max(runtime_->LatestAcceptedActionUs(),
                                         bridge_->published_gate().last_stamp_us());
      release_ = StandingOwnsLoop() ? ReleaseState::kWaitNewAction
                                    : ReleaseState::kSwitchStanding;
      return;
    case EventKind::Deactivate:
      bridge_->EndOutput();  // stop this generation's candidates before confirming idle
      prep_ = PrepState::kIdle;
      release_ = ReleaseState::kNone;
      lifecycle_.sourceIdle();
      return;
    case EventKind::Shutdown:
      // Accepted also as a preparation cancel (see the adapter's stdio lifecycle note).
      prep_ = PrepState::kIdle;
      release_ = ReleaseState::kNone;
      if (bridge_ != nullptr) bridge_->EndOutput();
      return;  // cleanup + readyToExit happen in DriveProtocol, off the gate mutex
  }
}

void ManagedEntry::DrivePrepare()
{
  if (prep_ == PrepState::kIdle || prep_ == PrepState::kPreparedDone) return;
  if (runtime_->SafetyLatched()) {
    FailOnce("prepare-fault", runtime_->SafetyLatchWord());
    return;
  }
  switch (prep_) {
    case PrepState::kWaitSensors:
      // Do not engage a commanding business state before real feedback exists: with no
      // feedback the preparation simply keeps waiting (the arbiter may cancel it).
      if (!runtime_->ArbiterSensorsFresh()) return;
      runtime_->ArbiterRequestJointDefault();
      prep_ = PrepState::kJointDefault;
      return;
    case PrepState::kJointDefault:
      if (runtime_->CurrentMode() == HardwareRuntime::Mode::JOINT_DEFAULT_HOLD &&
          runtime_->JointDefaultComplete()) {
        runtime_->ArbiterRequestStandingPolicy();
        prep_ = PrepState::kStandingBlend;
      }
      return;
    case PrepState::kStandingBlend:
      if (StandingOwnsLoop()) prep_ = PrepState::kVerify;
      return;
    case PrepState::kSwitchStanding: {
      // The arbiter's near-stillness gate protects this switch; retry about once a second
      // while the previous policy settles.
      if (StandingOwnsLoop()) {
        prep_ = PrepState::kVerify;
        return;
      }
      if (NowUs() - switch_retry_us_ < 1000000) return;
      switch_retry_us_ = NowUs();
      runtime_->ArbiterRequestStandingPolicy();
      return;
    }
    case PrepState::kVerify:
      // ready-to-takeover only after the arbiter-visible proof: standing active, a fresh
      // accepted action, and at least one candidate frame already published this
      // generation (the bridge counts from BeginGeneration).
      if (!StandingOwnsLoop()) {
        prep_ = PrepState::kStandingBlend;  // lost the loop mid-verify: re-engage
        return;
      }
      if (!PublishedFreshFor(lifecycle_.generation(), 80000)) return;
      lifecycle_.prepared();
      prep_ = PrepState::kPreparedDone;
      return;
    default:
      return;
  }
}

void ManagedEntry::DriveRelease()
{
  if (release_ == ReleaseState::kNone) return;
  if (runtime_->SafetyLatched()) {
    FailOnce("release-fault", runtime_->SafetyLatchWord());
    return;
  }
  if (release_ == ReleaseState::kSwitchStanding) {
    // Return to the safe standing policy first (the original business switch path), then
    // wait for its first post-switch action as the hand-back frame.
    if (!StandingOwnsLoop()) {
      if (NowUs() - switch_retry_us_ < 1000000) return;
      switch_retry_us_ = NowUs();
      runtime_->ArbiterRequestStandingPolicy();
      return;
    }
    release_close_action_us_ = std::max(runtime_->LatestAcceptedActionUs(),
                                       bridge_->published_gate().last_stamp_us());
    release_ = ReleaseState::kWaitNewAction;
    return;
  }
  // kWaitNewAction: the release is complete when a NEW action was accepted after the gate
  // closed (a republished 50 Hz action never counts) and the robot is near-still by the
  // business's own switch gate. Candidates keep flowing throughout.
  if (!StandingOwnsLoop()) return;
  if (!PublishedFreshFor(lifecycle_.generation(), 80000)) return;
  const long long published_stamp = bridge_->published_gate().last_stamp_us();
  if (published_stamp <= release_close_action_us_) return;
  double angular = 0.0, leg = 0.0;
  if (!runtime_->SwitchGateOk(&angular, &leg)) return;
  release_ = ReleaseState::kNone;
  lifecycle_.releaseReady();
}

void ManagedEntry::DriveFailureWatch()
{
  if (fail_sent_) return;
  const Phase phase = lifecycle_.phase();
  if (phase == Phase::Idle || phase == Phase::Failed || phase == Phase::Exiting ||
      phase == Phase::ShuttingDown)
    return;
  if (runtime_ != nullptr && runtime_->SafetyLatched()) {
    FailOnce("runtime-latched", runtime_->SafetyLatchWord());
  }
}

void ManagedEntry::DoShutdownCleanup()
{
  if (shutdown_cleanup_done_) return;
  shutdown_cleanup_done_ = true;
  // Candidates stop first (a cancelled or shutting-down source must not keep emitting),
  // then the socket/fixture, then the runtime threads are joined and evidence flushed.
  if (bridge_ != nullptr) bridge_->EndOutput();
  if (bridge_ != nullptr) bridge_->Stop();
  if (runtime_ != nullptr) runtime_->Shutdown();  // joins the runtime threads, flushes evidence
}

int ManagedEntry::Run()
{
  // The console socket path is a package-relative default (the wrapper runs from app/);
  // operators and tests may override it. The sim ball fixture publishes only on --sim and
  // only when the config asks for the stereo ball source.
  const std::string console_path =
      EnvOrDefault("X2_TENNIS_CONSOLE_SOCKET", "console.sock");
  HardwareConfigLoad config_load;
  std::string ball_topic;
  if (LoadHardwareConfigBase(config_path_, &config_load)) {
    if (config_load.config.ball_observation.source == HardwareConfig::BallSourceKind::kStereo) {
      ball_topic = config_load.config.ball_observation.topic;
    }
  } else {
    std::fprintf(stderr, "arbiter entry: config pre-read failed for %s (continuing; the "
                         "runtime performs the authoritative load)\n",
                 config_path_.c_str());
  }
  bridge_ = std::make_shared<ArbiterRuntimeBridge>(
      sim_target_, session_, control_topic_, console_path, ball_topic,
      [this](char ch) { ConsoleByteLocked(ch); });
  g_cancel_flag = bridge_->cancel_flag();

  // Shared preparation path (identical validation to --check-config): resolve, hash and
  // load every model before any node or thread exists.
  PreparedLaunch prepared;
  std::string prepare_error;
  if (!PrepareControllerLaunch(config_path_, "", "", &prepared, &prepare_error)) {
    std::fprintf(stderr, "startup refused: %s\n", prepare_error.c_str());
    return 1;
  }
  rclcpp::init(0, nullptr);
  runtime_ = std::make_shared<HardwareRuntime>("x2_tennis_arbiter_service", config_path_,
                                               /*observe_only=*/false, "keyboard", "", "",
                                               &prepared, bridge_.get());
  bridge_->Attach(runtime_.get(), runtime_.get());

  while (!g_stop_requested.load() && rclcpp::ok() && !exit_now_) {
    bool eof = false;
    {
      std::lock_guard<std::mutex> lock(gate_mutex_);
      try {
        for (const Event &event : lifecycle_.poll()) HandleEventLocked(event);
      } catch (const std::exception &error) {
        std::fprintf(stderr, "[arbiter] protocol input error: %s\n", error.what());
        eof = true;  // unrecoverable pipe state: clean up and exit
      }
      if (lifecycle_.eof()) eof = true;
    }
    if (lifecycle_.phase() == Phase::ShuttingDown && !shutdown_cleanup_done_) {
      DoShutdownCleanup();
      lifecycle_.readyToExit();
      exit_now_ = true;
      break;
    }
    if (eof) break;
    rclcpp::spin_some(runtime_);
    DrivePrepare();
    DriveRelease();
    DriveFailureWatch();
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  DoShutdownCleanup();
  rclcpp::shutdown();
  return 0;
}

}  // namespace

int main(int argc, char *argv[])
{
  const int protocol_fd = x2_service_adapter::prepareArbiterStdio();
  const std::vector<std::string> args(argv + 1, argv + argc);
  if (args.size() < 3 || args.size() > 4 ||
      (args[0] != "--sim" && args[0] != "--real")) {
    std::fprintf(stderr,
                 "usage: x2_tennis_arbiter_service --sim|--real SESSION CONTROL_TOPIC "
                 "[CONFIG]\n");
    return 2;
  }
  std::signal(SIGTERM, OnSignal);
  std::signal(SIGINT, OnSignal);
  const std::string config_path =
      args.size() == 4 ? args[3]
                       : EnvOrDefault("X2_TENNIS_CONFIG", "config/hardware/x2_tennis_hardware.yaml");
  try {
    ManagedEntry entry(protocol_fd, args[0] == "--sim", args[1], args[2], config_path);
    const int code = entry.Run();
    ::close(protocol_fd);
    return code;
  } catch (const std::exception &error) {
    std::fprintf(stderr, "x2_tennis_arbiter_service: %s\n", error.what());
    if (rclcpp::ok()) rclcpp::shutdown();
    ::close(protocol_fd);
    return 1;
  }
}
