#pragma once

// Arbiter stdio lifecycle port, copied from the X2 Arbiter copyable example
// (examples/service_adapter/stdio_lifecycle.hpp at the arbiter revision this adapter was
// built against). One behavioural extension over the example, documented here and in
// docs/arbiter-adapter.html: `shutdown` is ALSO accepted while a preparation is in flight
// (Phase::Preparing), where it cancels the preparation instead of answering
// `error code=invalid-state`. The arbiter treats a shutdown that arrives after a
// handover was accepted as a cancellation and may terminate the process group; its
// clean-environment probe sends exactly that sequence (prepare-takeover, working,
// shutdown) and requires `ready-to-exit` plus exit 0, so the candidate-only entry must
// honour it. Every wire format, phase order and acknowledgement is unchanged.

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace x2_service_adapter {

// Call before rclcpp::init or any library that might write to stdout. It keeps
// the original stdout as the protocol pipe, redirects ordinary stdout to
// stderr, and verifies that this process was launched by the arbiter.
// The returned fd belongs to the caller and should be closed on exit.
int prepareArbiterStdio();

enum class Phase {
  Idle, Preparing, Prepared, Activating, Active, EnablingBusiness, Business,
  ReleaseRequested, Releasing, ReleaseReady, ReleaseBlocked, Deactivating,
  ShuttingDown, Exiting, Failed
};

enum class EventKind {
  Prepare, Activate, TakeoverComplete, PrepareRelease, Deactivate, Shutdown
};

struct Event {
  EventKind kind;
  uint64_t generation;
  std::string entry_policy;
};

// Single-threaded lifecycle port. Call poll() regularly, handle its events in
// order, and call the corresponding completion method. Preparing and releasing
// may finish asynchronously; the application decides when it is genuinely
// ready. This class knows no policy, robot feedback, HAL, or safety threshold.
class Lifecycle {
public:
  Lifecycle(int input_fd, int protocol_output_fd);

  // Reads all currently available complete lines. EOF means the arbiter has
  // closed its pipe: stop this entry and every child it started promptly.
  std::vector<Event> poll();
  bool eof() const { return eof_; }
  Phase phase() const { return phase_; }
  uint64_t generation() const { return generation_; }
  const std::string &entryPolicy() const { return entry_policy_; }
  bool businessAllowed() const { return phase_ == Phase::Business; }
  bool exitRequested() const { return phase_ == Phase::Exiting; }

  // Async completions. Call prepared() only after a complete, fresh candidate
  // with this generation has been published. Both release errors keep supplying
  // fresh candidates; a later prepare-release retries with the same generation.
  // releaseBusy() is ONLY for a no-op or fully restored release attempt: the
  // policy, business state, and dependencies must still support normal business
  // input. It reopens the business gate. releaseFailed() leaves the gate closed
  // when release preparation may have partially changed that state.
  void prepared();
  void releaseReady();
  void releaseBusy(const std::string &detail = "");
  void releaseFailed(const std::string &detail = "");
  void fail(const std::string &code, const std::string &detail = "");

  // Ask to return after takeover-complete. With no mode, Arbiter uses the
  // latest operator-selected local return mode/motion. An explicit mode requires
  // Arbiter's global allow_service_return_target setting. Tracking also needs
  // a local built-in .npz filename; other modes must not carry motion. Business input
  // closes immediately. All forms use prepare-release/ready-to-release.
  void requestRelease(const std::string &mode = "", const std::string &motion = "");

  // Synchronous event acknowledgements: apply the application's side effect
  // first, then call the matching method. In particular stop candidate output
  // before sourceIdle(), and finish cleanup before readyToExit().
  void sourceActive();
  void businessReady();
  void sourceIdle();
  void readyToExit();

private:
  void handleLine(const std::string &line, std::vector<Event> &events);
  void send(const std::string &body);
  void require(Phase expected, const char *operation) const;

  const int input_fd_;
  const int output_fd_;
  std::string input_;
  Phase phase_ = Phase::Idle;
  uint64_t generation_ = 0;
  std::string entry_policy_; // One direct takeover entry per process session.
  bool eof_ = false;
};

} // namespace x2_service_adapter
