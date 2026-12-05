#pragma once

// Candidate frame publisher, copied verbatim from the X2 Arbiter copyable example
// (examples/service_adapter/candidate_publisher.hpp). No deviation.

#include <rclcpp/rclcpp.hpp>
#include <x2_module_interfaces/msg/control_command.hpp>

#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

namespace x2_service_adapter {

// Copy this file into a service's integration target. The service keeps its
// own policy, feedback checks, joint mapping, limits, and standalone HAL path.
// This class only adds the arbiter envelope to an already complete candidate.
class CandidatePublisher {
public:
  using Command = x2_module_interfaces::msg::ControlCommand;

  CandidatePublisher(rclcpp::Node &node, std::string topic, std::string session)
      : session_(std::move(session)) {
    if (session_.empty() || topic.empty() || topic.front() != '/')
      throw std::invalid_argument("candidate needs a session and absolute topic");
    publisher_ = node.create_publisher<Command>(topic, rclcpp::SensorDataQoS());
  }

  // `frame` contains every joint and its torque/position bounds, plus the
  // service's own limit flags. Pass the CLOCK_MONOTONIC timestamp taken when
  // the original policy action was produced, not when this 500 Hz publish
  // happens. Reusing an action must reuse its original timestamp. Call publish
  // from one thread per instance; generation_ and sequence_ are not locked.
  void publish(uint64_t generation, int64_t original_generated_steady_ns,
               Command frame) {
    if (generation == 0 || original_generated_steady_ns <= 0)
      throw std::invalid_argument("candidate generation and timestamp must be positive");
    if (generation < generation_)
      throw std::invalid_argument("candidate generation moved backwards");
    if (generation > generation_) {
      generation_ = generation;
      sequence_ = 0;
    }
    if (sequence_ == std::numeric_limits<uint64_t>::max())
      throw std::overflow_error("candidate sequence overflow");
    // Header is caller-owned ROS metadata; neither clock field is restamped.
    frame.session_id = session_;
    frame.generation = generation_;
    frame.sequence = ++sequence_;
    frame.generated_steady_ns = original_generated_steady_ns;
    publisher_->publish(frame);
  }

private:
  const std::string session_;
  rclcpp::Publisher<Command>::SharedPtr publisher_;
  uint64_t generation_ = 0;
  uint64_t sequence_ = 0;
};

} // namespace x2_service_adapter
