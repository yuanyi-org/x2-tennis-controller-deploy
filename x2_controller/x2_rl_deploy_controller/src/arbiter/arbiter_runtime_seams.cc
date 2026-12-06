// HardwareRuntime member definitions for the Arbiter candidate-only entry (partial-class
// split, like every hardware_*.cc file). Only the managed entry calls these; no native
// path reaches them. They observe private runtime state and add the managed console byte
// path — the same interception the native KeyboardLoop applies, reached from the bridge's
// console socket under the managed entry's business gate.

#include <algorithm>
#include <cctype>
#include <string>

#include "x2_rl_deploy_controller/hardware_runtime.h"
#include "x2_rl_deploy_controller/detail/hardware_runtime_internal.h"
#include "x2_rl_deploy_controller/detail/numeric_checks.h"

bool HardwareRuntime::JointDefaultComplete() const
{
  return joint_default_runner_ != nullptr && joint_default_runner_->joint_default_complete();
}

std::string HardwareRuntime::PolicyOwner() const
{
  return policy_manager_ != nullptr ? policy_manager_->owner() : std::string();
}

std::string HardwareRuntime::SafetyLatchWord() const
{
  if (!safety_.latched()) return std::string();
  // The protocol error `detail` field carries one no-space ASCII word. The latch reason
  // is written for humans ("sensor timeout", "operator_stop"); keep the word shape.
  std::string word = safety_.reason() + "_" + safety_.detail();
  for (char &c : word) {
    const bool keep = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
                      (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '.';
    if (!keep) c = '_';
  }
  if (word.size() > 64) word.resize(64);
  return word;
}

long long HardwareRuntime::LatestAcceptedActionUs()
{
  std::lock_guard<std::mutex> lock(inference_mutex_);
  return latest_inference_.valid ? latest_inference_.created_us : 0;
}

long long HardwareRuntime::CandidateStampUs()
{
  const Mode mode = mode_.load(std::memory_order_acquire);
  if (CommandingMode(mode)) {
    // A commanding mode publishes the manager's immutable command snapshot: the frame's
    // life is the accepted ACTION's life, so the stamp is the acceptance instant and a
    // 500 Hz republish keeps it. Zero before the first acceptance in this mode.
    return LatestAcceptedActionUs();
  }
  // Damping modes dispatch a command recomputed from measured state every cycle, so the
  // stamp is this composition's own time.
  return NowUs();
}

bool HardwareRuntime::ArbiterSensorsFresh() const
{
  const long long now_ms = NowUs() / 1000LL;
  // Require every armed source to be inside the configured sensor timeouts and the
  // balance-critical groups well inside them: the managed entry engages the business
  // (which starts commanding through the arbiter) only on live feedback. -1 means no
  // source has ever been armed, which is the same as "not fresh".
  const long long worst_all = safety_.WorstSensorAgeUs(now_ms);
  const long long worst_critical = safety_.WorstCriticalSensorAgeUs(now_ms);
  if (worst_all < 0 || worst_critical < 0) return false;
  return worst_all <= static_cast<long long>(cfg_.safety.non_critical_sensor_timeout_ms) * 1000LL &&
         worst_critical <= static_cast<long long>(cfg_.safety.sensor_timeout_ms) * 1000LL / 2;
}

void HardwareRuntime::ManagedConsoleByte(char ch)
{
  // The native KeyboardLoop's byte interception, unchanged: an arrow key is three bytes
  // (ESC [ X), so a byte that starts or continues a sequence is consumed here and never
  // reaches the key handler.
  if (keyboard_twist_source_ != nullptr) {
    const std::int64_t now_ns = x2::detail::MonotonicNowUs() * 1000;
    const bool pending = keyboard_twist_source_->WantsByte(now_ns);
    keyboard_twist_source_->OnByte(ch, now_ns);
    if (pending || ch == '\x1b') return;
  }
  HandleKey(ch);
}

void HardwareRuntime::ResetConsolePending()
{
  // Drop an armed-but-unexecuted 'a' modifier so a gate closure cannot leave a pending
  // arm that a later byte would complete into a stale command. Only the managed console
  // path writes arm_pending_ in a bridged runtime, and the caller holds the same gate
  // mutex the console byte path is admitted under.
  arm_pending_ = false;
}
