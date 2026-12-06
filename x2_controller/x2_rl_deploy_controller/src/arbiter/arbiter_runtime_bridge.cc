// ArbiterRuntimeBridge: candidate publishing, managed console socket, sim ball fixture.
// See arbiter_runtime_bridge.h for the ownership model. Every function here stays off the
// business paths: PublishComposed runs on the 500 Hz control thread and does one map-free
// frame build; the console thread only forwards bytes through the entry's gated dispatch.

#include "arbiter_runtime_bridge.h"

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <poll.h>
#include <pthread.h>
#include <signal.h>

#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <utility>

#include <aimdk_msgs/msg/joint_command.hpp>
#include <x2_module_interfaces/msg/control_command.hpp>
#include <x2_module_interfaces/msg/joint_position_limit.hpp>
#include <x2_module_interfaces/msg/joint_torque_limit.hpp>

#include "x2_rl_deploy_controller/hardware_runtime.h"
#include "x2_rl_deploy_controller/robot_model.h"

namespace x2::arbiter {
namespace {

constexpr int kConsoleBacklog = 1;
constexpr auto kBallFixturePeriod = std::chrono::milliseconds(66);  // ~15 Hz, like the harness source

}  // namespace

ArbiterRuntimeBridge::ArbiterRuntimeBridge(bool sim_target, std::string session,
                                           std::string control_topic,
                                           std::string console_socket_path, std::string ball_topic,
                                           std::function<void(char)> console_dispatch)
    : sim_target_(sim_target),
      session_(std::move(session)),
      control_topic_(std::move(control_topic)),
      console_socket_path_(std::move(console_socket_path)),
      ball_topic_(std::move(ball_topic)),
      console_dispatch_(std::move(console_dispatch))
{
  BuildLimitTable();
}

ArbiterRuntimeBridge::~ArbiterRuntimeBridge()
{
  Stop();
}

void ArbiterRuntimeBridge::BuildLimitTable()
{
  // The same global model table the runtime's pipeline and torque ceiling read
  // (robot_model.h): per-joint position range and nominal actuator effort rating.
  for (const auto &[area, joints] : robot_model) {
    (void)area;
    for (const JointInfo &info : joints) {
      limits_[info.name] = JointLimitRow{info.lower_limit, info.upper_limit, info.effort_limit};
    }
  }
}

const ArbiterRuntimeBridge::JointLimitRow *ArbiterRuntimeBridge::LookupLimit(
    const std::string &name) const
{
  const auto it = limits_.find(name);
  return it == limits_.end() ? nullptr : &it->second;
}

std::string ArbiterRuntimeBridge::HalTopicPrefix() const
{
  return sim_target_ ? "/x2_sim/hal" : "/aima/hal";
}

void ArbiterRuntimeBridge::Attach(rclcpp::Node *node, HardwareRuntime *runtime)
{
  node_ = node;
  runtime_ = runtime;
  publisher_ = std::make_unique<x2_service_adapter::CandidatePublisher>(*node, control_topic_,
                                                                        session_);
  if (sim_target_ && !ball_topic_.empty()) {
    // Sim-only stand-in for the external perception publisher (the original simulator
    // harness's tennis shadow source; the robot's ESS stereo estimator on hardware).
    // Owned by this process and stopped with it.
    ball_pub_ = node_->create_publisher<geometry_msgs::msg::PointStamped>(
        ball_topic_, rclcpp::SensorDataQoS());
    ball_timer_ = node_->create_wall_timer(kBallFixturePeriod,
                                           [this] { PublishBallFixture(); });
    RCLCPP_INFO(node_->get_logger(),
                "[arbiter] sim ball estimate fixture: publishing %s at ~15 Hz (camera-optical "
                "metres); on hardware this topic belongs to the ESS stereo estimator",
                ball_topic_.c_str());
  }
  console_thread_ = std::thread(&ArbiterRuntimeBridge::ConsoleLoop, this);
  RCLCPP_INFO(node_->get_logger(), "[arbiter] managed console socket: %s",
              console_socket_path_.c_str());
}

void ArbiterRuntimeBridge::Stop()
{
  if (stopping_.exchange(true)) {
    if (console_thread_.joinable()) console_thread_.join();
    return;
  }
  if (listen_fd_ >= 0) {
    // Wake a poll()-blocked console thread; the loop re-checks stopping_.
    ::shutdown(listen_fd_, SHUT_RDWR);
    ::close(listen_fd_);
    listen_fd_ = -1;
  }
  if (console_thread_.joinable()) console_thread_.join();
  ball_timer_.reset();
  ball_pub_.reset();
  ::unlink(console_socket_path_.c_str());
}

void ArbiterRuntimeBridge::BeginGeneration(uint64_t generation)
{
  std::lock_guard<std::mutex> lock(publish_mutex_);
  generation_.store(generation, std::memory_order_release);
  published_frames_.store(0, std::memory_order_relaxed);  // per-generation proof counter
  output_enabled_.store(true, std::memory_order_release);
}

void ArbiterRuntimeBridge::EndOutput()
{
  // Serialized against an in-flight PublishComposed: on return, no publish of
  // this generation can still be running, so a caller that confirms source
  // idle afterwards emits no post-idle candidate. Cancellation (signal) is
  // terminal and never re-armed by BeginGeneration.
  std::lock_guard<std::mutex> lock(publish_mutex_);
  output_enabled_.store(false, std::memory_order_release);
}

CandidateFreshnessGate ArbiterRuntimeBridge::published_gate() const
{
  std::lock_guard<std::mutex> lock(publish_mutex_);
  return published_gate_;
}

void ArbiterRuntimeBridge::PublishBallFixture()
{
  if (ball_pub_ == nullptr || node_ == nullptr) return;
  geometry_msgs::msg::PointStamped sample;
  sample.header.stamp = node_->now();
  sample.header.frame_id = "ball_camera_fixture";
  // Camera-optical frame (x right, y down, z forward), metres: a ball held ~0.8 m in front
  // of the stereo head. The estimate store accepts any finite sample; the value only has
  // to be a physically plausible standing-in one.
  sample.point.x = 0.05;
  sample.point.y = 0.10;
  sample.point.z = 0.80;
  ball_pub_->publish(sample);
}

void ArbiterRuntimeBridge::ConsoleLoop()
{
  ::unlink(console_socket_path_.c_str());  // a stale socket from a crash must not block bind
  listen_fd_ = ::socket(AF_UNIX, SOCK_STREAM, 0);
  if (listen_fd_ < 0) {
    std::fprintf(stderr, "[arbiter] console socket create failed: %s\n", std::strerror(errno));
    return;
  }
  sockaddr_un address{};
  address.sun_family = AF_UNIX;
  if (console_socket_path_.size() >= sizeof(address.sun_path)) {
    std::fprintf(stderr, "[arbiter] console socket path too long: %s\n",
                 console_socket_path_.c_str());
    ::close(listen_fd_);
    listen_fd_ = -1;
    return;
  }
  std::strncpy(address.sun_path, console_socket_path_.c_str(), sizeof(address.sun_path) - 1);
  if (::bind(listen_fd_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) != 0 ||
      ::listen(listen_fd_, kConsoleBacklog) != 0) {
    std::fprintf(stderr, "[arbiter] console socket bind/listen failed on %s: %s\n",
                 console_socket_path_.c_str(), std::strerror(errno));
    ::close(listen_fd_);
    listen_fd_ = -1;
    return;
  }
  while (!stopping_.load(std::memory_order_acquire)) {
    struct pollfd fds{listen_fd_, POLLIN, 0};
    const int ready = ::poll(&fds, 1, 200);
    if (ready < 0) {
      if (errno == EINTR) continue;
      break;
    }
    if (ready == 0 || (fds.revents & POLLIN) == 0) continue;
    const int client = ::accept(listen_fd_, nullptr, nullptr);
    if (client < 0) {
      if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue;
      break;
    }
    ServeConsoleClient(client);
  }
  if (listen_fd_ >= 0) {
    ::close(listen_fd_);
    listen_fd_ = -1;
  }
}

void ArbiterRuntimeBridge::ServeConsoleClient(int client_fd)
{
  // One client at a time; bytes are forwarded one by one through the entry's gated
  // dispatch. A disconnect is only an operator leaving: the stop authority is the
  // arbiter's, so EOF here latches nothing.
  while (!stopping_.load(std::memory_order_acquire)) {
    struct pollfd fds{client_fd, POLLIN, 0};
    const int ready = ::poll(&fds, 1, 200);
    if (ready < 0) {
      if (errno == EINTR) continue;
      break;
    }
    if (ready == 0 || (fds.revents & POLLIN) == 0) {
      if (fds.revents & (POLLHUP | POLLERR)) break;
      continue;
    }
    char ch = 0;
    const ssize_t n = ::read(client_fd, &ch, 1);
    if (n <= 0) {
      if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) continue;
      break;  // EOF or error: close this client, keep listening
    }
    if (console_dispatch_) {
      console_dispatch_(ch);
      console_admitted_.fetch_add(1, std::memory_order_relaxed);
    }
  }
  ::close(client_fd);
}

void ArbiterRuntimeBridge::PublishComposed(const CommandComposition &composition)
{
  // Fast-path check outside the lock; the authoritative check runs under the
  // publish mutex as the last step before the DDS write, so a gate closure or
  // a cancellation cannot be overtaken by this frame.
  if (!output_enabled_.load(std::memory_order_acquire) || publisher_ == nullptr) return;
  // The frame carries the exact composed command the native loop would publish to HAL.
  // The advisory limit flags are false: this business has no total-torque clip and no
  // joint-limit clip on its own targets (its torque ceiling rewrites position targets
  // upstream, in PublishGroupCommands, before this seam).
  x2_module_interfaces::msg::ControlCommand frame;
  frame.header.stamp = node_ != nullptr ? node_->now() : rclcpp::Time(0, 0, RCL_ROS_TIME);
  frame.apply_torque_limits = false;
  frame.apply_position_limits = false;
  for (const ComposedGroupCommand &group : composition.groups) {
    for (const ComposedJointCommand &joint : group.joints) {
      const JointLimitRow *limit = LookupLimit(joint.name);
      if (limit == nullptr) {
        if (!limit_fault_logged_.exchange(true)) {
          std::fprintf(stderr, "[arbiter] candidate joint without a robot-model limit: %s\n",
                       joint.name.c_str());
        }
        return;  // drop the whole frame: an incomplete candidate is worse than none
      }
      aimdk_msgs::msg::JointCommand command;
      command.name = joint.name;
      command.position = joint.position;
      command.velocity = joint.velocity;
      command.effort = joint.effort;
      command.stiffness = joint.stiffness;
      command.damping = joint.damping;
      frame.joints.push_back(command);
      x2_module_interfaces::msg::JointTorqueLimit torque;
      torque.name = joint.name;
      torque.lower = -limit->effort;
      torque.upper = limit->effort;
      frame.torque_limits.push_back(torque);
      x2_module_interfaces::msg::JointPositionLimit position;
      position.name = joint.name;
      position.lower = limit->lower;
      position.upper = limit->upper;
      frame.position_limits.push_back(position);
    }
  }
  if (frame.joints.empty()) return;
  const long long stamp_us = runtime_ != nullptr ? runtime_->CandidateStampUs() : 0;
  if (stamp_us <= 0) return;  // commanding before the first accepted action: nothing fresh to send
  // Critical section: enable check + cancellation check + stamp + publish +
  // published-gate record are one linearizable step. Blocking SIGTERM/SIGINT
  // for its duration keeps the async-signal cancellation flag from splitting
  // the check from the write: a frame is either fully pre-signal or suppressed.
  sigset_t block, previous;
  sigemptyset(&block);
  sigaddset(&block, SIGTERM);
  sigaddset(&block, SIGINT);
  pthread_sigmask(SIG_BLOCK, &block, &previous);
  try {
    std::lock_guard<std::mutex> lock(publish_mutex_);
    if (!output_enabled_.load(std::memory_order_acquire) ||
        cancelled_.load(std::memory_order_acquire)) {
      pthread_sigmask(SIG_SETMASK, &previous, nullptr);
      return;
    }
    const uint64_t generation = generation_.load(std::memory_order_acquire);
    publisher_->publish(generation, stamp_us * 1000LL, std::move(frame));
    published_gate_.RecordPublished(generation, stamp_us);
    published_frames_.fetch_add(1, std::memory_order_relaxed);
    pthread_sigmask(SIG_SETMASK, &previous, nullptr);
  } catch (const std::exception &error) {
    pthread_sigmask(SIG_SETMASK, &previous, nullptr);
    // CandidatePublisher throws on generation regression or sequence overflow; both are
    // unrecoverable wiring faults. Stop emitting rather than spamming broken frames.
    if (!limit_fault_logged_.exchange(true)) {
      std::fprintf(stderr, "[arbiter] candidate publish failed: %s\n", error.what());
    }
    output_enabled_.store(false, std::memory_order_release);
  }
}

}  // namespace x2::arbiter
