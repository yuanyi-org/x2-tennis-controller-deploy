#pragma once

// Concrete Arbiter integration bridge installed by the managed entry (arbiter_entry.cc).
// It owns the three edges the candidate-only entry adds around the unchanged business
// core: the candidate ControlCommand publisher, the managed console socket (the original
// keyboard surface, stdin now belonging to the Arbiter protocol), and — on the sim target
// only — the ball-estimate fixture publisher that replaces the external perception input
// the original simulator harness provided (x2_docker's tennis_shadow node; on hardware the
// ESS stereo estimator publishes the same topic beside the service and nothing is started
// here).

#include <atomic>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <thread>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include "adapter/candidate_publisher.hpp"
#include "x2_rl_deploy_controller/arbiter_bridge.h"

class HardwareRuntime;

namespace x2::arbiter {

class ArbiterRuntimeBridge final : public RuntimeBridge {
 public:
  struct JointLimitRow {
    double lower{0.0};
    double upper{0.0};
    double effort{0.0};
  };

  /// `console_dispatch` receives every byte from the managed console socket; the managed
  /// entry implements it as the gated admission (gate mutex + businessAllowed + the
  /// runtime's ManagedConsoleByte), so check-and-dispatch happen under one lock.
  explicit ArbiterRuntimeBridge(bool sim_target, std::string session, std::string control_topic,
                                std::string console_socket_path, std::string ball_topic,
                                std::function<void(char)> console_dispatch);
  ~ArbiterRuntimeBridge() override;

  ArbiterRuntimeBridge(const ArbiterRuntimeBridge &) = delete;
  ArbiterRuntimeBridge &operator=(const ArbiterRuntimeBridge &) = delete;

  /// Create the candidate publisher (+ the sim ball fixture when configured) on the node
  /// and start the console thread. Called once after the HardwareRuntime constructor
  /// returned (the runtime pointer is only used for the candidate stamp afterwards).
  void Attach(rclcpp::Node *node, HardwareRuntime *runtime);

  /// Stop the console thread, close+unlink the socket, drop the ball fixture. Called on
  /// every exit path (shutdown, EOF, signal, failure) before the runtime is shut down.
  void Stop();

  /// Protocol-thread controls (the managed entry's protocol thread is the only writer):
  /// bind a new generation and start emitting candidates; stop emitting (deactivate,
  /// shutdown, EOF, failure). The 500 Hz control thread only reads the atomics.
  void BeginGeneration(uint64_t generation);
  void EndOutput();

  /// Candidate frames published for the currently bound generation (diagnostics only).
  uint64_t published_frames() const { return published_frames_.load(std::memory_order_relaxed); }
  /// Console bytes admitted to the business (diagnostics only).
  uint64_t console_bytes_admitted() const { return console_admitted_.load(std::memory_order_relaxed); }
  /// The managed console socket path (documented for operators and tests).
  const std::string &console_socket_path() const { return console_socket_path_; }

  // RuntimeBridge interface (called from the runtime's 500 Hz control thread).
  std::string HalTopicPrefix() const override;
  void PublishComposed(const CommandComposition &composition) override;

 private:
  void ConsoleLoop();
  void ServeConsoleClient(int client_fd);
  void PublishBallFixture();
  const JointLimitRow *LookupLimit(const std::string &name) const;
  void BuildLimitTable();

  const bool sim_target_;
  const std::string session_;
  const std::string control_topic_;
  const std::string console_socket_path_;
  const std::string ball_topic_;
  const std::function<void(char)> console_dispatch_;

  rclcpp::Node *node_{nullptr};
  HardwareRuntime *runtime_{nullptr};
  std::unique_ptr<x2_service_adapter::CandidatePublisher> publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr ball_pub_;
  rclcpp::TimerBase::SharedPtr ball_timer_;

  std::map<std::string, JointLimitRow> limits_;
  std::atomic<uint64_t> generation_{0};
  std::atomic<bool> output_enabled_{false};
  std::atomic<uint64_t> published_frames_{0};
  std::atomic<uint64_t> console_admitted_{0};
  std::atomic<bool> limit_fault_logged_{false};

  std::thread console_thread_;
  std::atomic<bool> stopping_{false};
  int listen_fd_{-1};
};

}  // namespace x2::arbiter
