// Arbiter stdio lifecycle port, copied from the X2 Arbiter copyable example
// (examples/service_adapter/stdio_lifecycle.cpp). The single deviation from the example is
// in handleLine's `shutdown` branch: it is accepted in Phase::Preparing as a cancellation
// of the in-flight preparation (see the header comment for the arbiter-side contract that
// requires it). Everything else is byte-identical.

#include "stdio_lifecycle.hpp"

#include <charconv>
#include <cerrno>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <sys/prctl.h>
#include <unistd.h>

namespace x2_service_adapter {
namespace {
constexpr std::string_view prefix = "<ctrl-notice>";
constexpr std::string_view suffix = "</ctrl-notice>";

std::runtime_error systemError(const char *what) {
  return std::runtime_error(std::string(what) + ": " + std::strerror(errno));
}

bool atom(std::string_view word) {
  if (word.empty()) return false;
  for (unsigned char c : word)
    if (c < 0x21 || c > 0x7e || c == '=' || c == '<' || c == '>') return false;
  return true;
}

bool entryName(std::string_view name) {
  if (name.empty() || name.size() > 64) return false;
  for (size_t i = 0; i < name.size(); ++i) {
    const char c = name[i];
    const bool letter = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z');
    if (i == 0 && !letter) return false;
    if (!letter && !(c >= '0' && c <= '9') && c != '_' && c != '-')
      return false;
  }
  return true;
}

bool motionName(std::string_view name) {
  if (name.size() < 5 || name.substr(name.size() - 4) != ".npz" ||
      name.find("..") != std::string_view::npos) return false;
  for (size_t i = 0; i < name.size(); ++i) {
    const char c = name[i];
    const bool letter = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z');
    const bool digit = c >= '0' && c <= '9';
    if (!letter && !digit && c != '_' &&
        !(i > 0 && (c == '.' || c == '-'))) return false;
  }
  return true;
}

std::string errorBody(const std::string &code, const std::string &detail) {
  if (!atom(code) || (!detail.empty() && !atom(detail)))
    throw std::invalid_argument("invalid ASCII error code or detail");
  std::string body = "error code=" + code;
  if (!detail.empty()) body += " detail=" + detail;
  if (body.size() > 256)
    throw std::invalid_argument("error notice exceeds 256 bytes");
  return body;
}

struct Command {
  std::string_view token;
  uint64_t generation = 0;
  std::string_view entry_policy;
};

std::optional<Command> parse(std::string_view line) {
  if (line.size() < prefix.size() + suffix.size() + 1 ||
      line.size() > prefix.size() + suffix.size() + 256 ||
      line.substr(0, prefix.size()) != prefix ||
      line.substr(line.size() - suffix.size()) != suffix) return std::nullopt;
  const auto body = line.substr(prefix.size(),
                                line.size() - prefix.size() - suffix.size());
  const auto space = body.find(' ');
  const auto token = body.substr(0, space);
  if (!atom(token)) return std::nullopt;
  const bool with_generation = token == "activate-source" ||
      token == "takeover-complete" || token == "deactivate-source";
  uint64_t generation = 0;
  std::string_view entry_policy;
  if (token == "prepare-takeover") {
    if (space == std::string_view::npos) return std::nullopt;
    const auto field = body.substr(space + 1);
    constexpr std::string_view key = "entry_policy=";
    if (field.substr(0, key.size()) != key ||
        field.find(' ') != std::string_view::npos) return std::nullopt;
    entry_policy = field.substr(key.size());
    if (!entryName(entry_policy)) return std::nullopt;
  } else if (with_generation) {
    if (space == std::string_view::npos) return std::nullopt;
    const auto field = body.substr(space + 1);
    constexpr std::string_view key = "generation=";
    if (field.substr(0, key.size()) != key ||
        field.find(' ') != std::string_view::npos) return std::nullopt;
    const auto value = field.substr(key.size());
    if (value.empty()) return std::nullopt;
    const auto result = std::from_chars(value.data(), value.data() + value.size(),
                                        generation);
    if (result.ec != std::errc{} || result.ptr != value.data() + value.size() ||
        generation == 0) return std::nullopt;
  } else if (space != std::string_view::npos) return std::nullopt;
  if (token != "prepare-takeover" && token != "activate-source" &&
      token != "takeover-complete" && token != "prepare-release" &&
      token != "deactivate-source" &&
      token != "shutdown") return std::nullopt;
  return Command{token, generation, entry_policy};
}
} // namespace

int prepareArbiterStdio() {
  const int protocol_fd = ::fcntl(STDOUT_FILENO, F_DUPFD_CLOEXEC, 3);
  if (protocol_fd < 0) throw systemError("reserve protocol stdout");
  if (::dup2(STDERR_FILENO, STDOUT_FILENO) < 0) {
    ::close(protocol_fd);
    throw systemError("redirect ordinary stdout");
  }
  ::setenv("RCUTILS_LOGGING_USE_STDOUT", "0", 1);
  if (::prctl(PR_SET_PDEATHSIG, SIGTERM) < 0)
    throw systemError("set parent death signal");
  const char *parent = std::getenv("X2_ARBITER_PID");
  if (!parent || std::to_string(::getppid()) != parent)
    throw std::runtime_error("arbiter parent PID is required");
  return protocol_fd;
}

Lifecycle::Lifecycle(int input_fd, int protocol_output_fd)
    : input_fd_(input_fd), output_fd_(protocol_output_fd) {
  if (input_fd_ < 0 || output_fd_ < 0)
    throw std::invalid_argument("protocol fds must be open");
  const int flags = ::fcntl(input_fd_, F_GETFL, 0);
  if (flags < 0 || ::fcntl(input_fd_, F_SETFL, flags | O_NONBLOCK) < 0)
    throw systemError("set protocol stdin nonblocking");
}

void Lifecycle::require(Phase expected, const char *operation) const {
  if (phase_ != expected) throw std::logic_error(std::string(operation) +
                                                 " in wrong lifecycle phase");
}

void Lifecycle::send(const std::string &body) {
  if (body.empty() || body.size() > 256)
    throw std::invalid_argument("protocol notice body exceeds 256 bytes");
  const std::string line = std::string(prefix) + body + std::string(suffix) + "\n";
  size_t offset = 0;
  while (offset < line.size()) {
    const auto n = ::write(output_fd_, line.data() + offset, line.size() - offset);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) throw systemError("write protocol notice");
    offset += static_cast<size_t>(n);
  }
}

std::vector<Event> Lifecycle::poll() {
  std::vector<Event> events;
  if (eof_) return events;
  char buffer[512];
  for (;;) {
    const auto n = ::read(input_fd_, buffer, sizeof(buffer));
    if (n == 0) { eof_ = true; break; }
    if (n < 0) {
      if (errno == EINTR) continue;
      if (errno == EAGAIN || errno == EWOULDBLOCK) break;
      throw systemError("read protocol stdin");
    }
    input_.append(buffer, static_cast<size_t>(n));
    if (input_.size() > 1024) throw std::runtime_error("protocol input overflow");
    size_t end;
    while ((end = input_.find('\n')) != std::string::npos) {
      std::string line = input_.substr(0, end);
      input_.erase(0, end + 1);
      handleLine(line, events);
    }
    if (input_.size() > prefix.size() + 256 + suffix.size())
      throw std::runtime_error("protocol line too long");
  }
  return events;
}

void Lifecycle::handleLine(const std::string &line, std::vector<Event> &events) {
  const auto command = parse(line);
  if (!command) { send("error code=malformed"); return; }
  const auto reject = [this] { send("error code=invalid-state"); };
  const auto wrong_generation = [this] { send("error code=generation"); };
  const auto token = command->token;
  if (token == "prepare-takeover") {
    if (phase_ != Phase::Idle) {
      reject(); return;
    }
    if (!entry_policy_.empty() && entry_policy_ != command->entry_policy) {
      reject(); return;
    }
    entry_policy_ = command->entry_policy;
    if (generation_ == std::numeric_limits<uint64_t>::max())
      throw std::overflow_error("service generation exhausted");
    ++generation_;
    phase_ = Phase::Preparing;
    send("working");
    events.push_back({EventKind::Prepare, generation_, entry_policy_});
  } else if (token == "activate-source") {
    if (command->generation != generation_) { wrong_generation(); return; }
    if (phase_ != Phase::Prepared) { reject(); return; }
    phase_ = Phase::Activating;
    events.push_back({EventKind::Activate, generation_, {}});
  } else if (token == "takeover-complete") {
    if (command->generation != generation_) { wrong_generation(); return; }
    if (phase_ != Phase::Active) { reject(); return; }
    phase_ = Phase::EnablingBusiness;
    events.push_back({EventKind::TakeoverComplete, generation_, {}});
  } else if (token == "prepare-release") {
    if (phase_ != Phase::Business && phase_ != Phase::ReleaseBlocked &&
        phase_ != Phase::ReleaseRequested) {
      reject(); return;
    }
    phase_ = Phase::Releasing; // businessAllowed() becomes false before ACK.
    send("working");
    events.push_back({EventKind::PrepareRelease, generation_, {}});
  } else if (token == "deactivate-source") {
    if (command->generation != generation_) { wrong_generation(); return; }
    if (phase_ != Phase::ReleaseReady) {
      reject(); return;
    }
    phase_ = Phase::Deactivating;
    events.push_back({EventKind::Deactivate, generation_, {}});
  } else if (token == "shutdown") {
    // The example rejects everything but Idle/Prepared. The arbiter may also send
    // `shutdown` to cancel a handover it already accepted (and its clean-environment
    // probe does exactly that while the service is still Preparing), so Preparing is
    // accepted here as a cancellation: the application aborts the preparation, cleans
    // up and reports ready-to-exit.
    if (phase_ != Phase::Idle && phase_ != Phase::Prepared && phase_ != Phase::Preparing) {
      reject(); return;
    }
    phase_ = Phase::ShuttingDown;
    send("working");
    events.push_back({EventKind::Shutdown, generation_, {}});
  }
}

void Lifecycle::prepared() {
  require(Phase::Preparing, "prepared");
  phase_ = Phase::Prepared;
  send("ready-to-takeover generation=" + std::to_string(generation_) +
       " entry_policy=" + entry_policy_);
}
void Lifecycle::sourceActive() {
  require(Phase::Activating, "sourceActive");
  phase_ = Phase::Active;
  send("source-active generation=" + std::to_string(generation_));
}
void Lifecycle::businessReady() {
  require(Phase::EnablingBusiness, "businessReady");
  phase_ = Phase::Business;
  send("business-enabled generation=" + std::to_string(generation_));
}
void Lifecycle::releaseReady() {
  require(Phase::Releasing, "releaseReady");
  phase_ = Phase::ReleaseReady;
  send("ready-to-release generation=" + std::to_string(generation_));
}
void Lifecycle::releaseBusy(const std::string &detail) {
  require(Phase::Releasing, "releaseBusy");
  const auto body = errorBody("release-busy", detail);
  phase_ = Phase::Business;
  send(body);
}
void Lifecycle::releaseFailed(const std::string &detail) {
  require(Phase::Releasing, "releaseFailed");
  const auto body = errorBody("release-failed", detail);
  phase_ = Phase::ReleaseBlocked;
  send(body);
}
void Lifecycle::sourceIdle() {
  require(Phase::Deactivating, "sourceIdle");
  phase_ = Phase::Idle;
  send("source-idle generation=" + std::to_string(generation_));
}
void Lifecycle::readyToExit() {
  require(Phase::ShuttingDown, "readyToExit");
  phase_ = Phase::Exiting;
  send("ready-to-exit");
}

void Lifecycle::requestRelease(const std::string &mode, const std::string &motion) {
  require(Phase::Business, "requestRelease");
  std::string body = "request-release";
  if (mode.empty()) {
    if (!motion.empty())
      throw std::invalid_argument("return motion requires mode=Tracking");
  } else {
    if (mode != "Passive" && mode != "Damping" && mode != "FixStand" &&
        mode != "Velocity" && mode != "Tracking")
      throw std::invalid_argument("invalid return mode");
    if (mode == "Tracking" && !motionName(motion))
      throw std::invalid_argument("Tracking requires a built-in .npz motion filename");
    if (mode != "Tracking" && !motion.empty())
      throw std::invalid_argument("return motion is only valid with Tracking");
    body += " mode=" + mode;
    if (!motion.empty()) body += " motion=" + motion;
  }
  if (body.size() > 256)
    throw std::invalid_argument("release request exceeds 256 bytes");
  phase_ = Phase::ReleaseRequested; // Close business input before notifying arbiter.
  send(body);
}

void Lifecycle::fail(const std::string &code, const std::string &detail) {
  const auto body = errorBody(code, detail);
  if (phase_ == Phase::Idle || phase_ == Phase::Exiting || phase_ == Phase::Failed)
    throw std::logic_error("fail in wrong lifecycle phase");
  phase_ = Phase::Failed;
  send(body);
}

} // namespace x2_service_adapter
