// HardwareRuntime: the ROS input/output edge.
//
// Subscriptions and publishers, the joint group and IMU callbacks that feed the sensor
// snapshot, the tracking anchor read, and the bounded receive-path diagnostics (one cheap
// capture, one emitter).
//
// This is a partial-class split: every hardware_*.cc file in this package defines members of
// the one class declared in hardware_runtime.h.

#include "x2_rl_deploy_controller/hardware_runtime.h"
#include "x2_rl_deploy_controller/anchor_contract.h"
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
using x2::detail::SourceStampStateName;

void HardwareRuntime::CreateSubscriptions(const rclcpp::QoS &qos)
{
  // The managed entry selects the feedback namespace from its --sim/--real argument via the
  // bridge; every native launch keeps the fixed hardware prefix. Only the FEEDBACK prefix
  // changes — the command publishers are unaffected (a bridged runtime builds none).
  const std::string hal_prefix =
      arbiter_bridge_ != nullptr ? arbiter_bridge_->HalTopicPrefix() : "/aima/hal";
  // The fixed group order is exactly the joint receive-topic order of the diagnostics helper
  // (kJointArm, kJointHead, kJointLeg, kJointWaist), so each subscription carries its own
  // diagnostic topic out of the one list both orders come from.  There is no group-name lookup
  // and no unknown-group case; the wiring test pins the two orders together.
  for (size_t g = 0; g < group_order_.size(); ++g) {
    const std::string &group = group_order_[g];
    const std::string topic = hal_prefix + "/joint/" + group + "/state";
    const ReceiveTopic diag_topic = static_cast<ReceiveTopic>(g);
    joint_subs_.push_back(create_subscription<aimdk_msgs::msg::JointStateArray>(
        topic, qos,
        [this, group, diag_topic](const aimdk_msgs::msg::JointStateArray::SharedPtr msg) {
          JointStateCallback(group, diag_topic, msg);
        }));
  }
  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      hal_prefix + "/imu/torso/state", qos,
      [this](const sensor_msgs::msg::Imu::SharedPtr msg) { TorsoImuCallback(msg); });
  // The chest IMU is the physical torso mount (topic name "chest"; the OTHER topic,
  // "torso", is the pelvis). It is subscribed unconditionally so a torso-IMU policy is
  // available without a restart, but it is only REQUIRED by the safety watchdog when a
  // loaded policy actually resolves to it, so a robot/firmware that never publishes it
  // does not latch while the mode is unused.
  chest_imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      hal_prefix + "/imu/chest/state", qos,
      [this](const sensor_msgs::msg::Imu::SharedPtr msg) { ChestImuCallback(msg); });
  if (control_input_ == "ps5") {
    joy_sub_ = create_subscription<sensor_msgs::msg::Joy>("/joy", qos,
                                                          [this](const sensor_msgs::msg::Joy::SharedPtr msg) {
                                                            JoyCallback(msg);
                                                          });
  }
}

void HardwareRuntime::CreatePublishers(const rclcpp::QoS &qos)
{
  for (const auto &group : group_order_) {
    const std::string topic = "/aima/hal/joint/" + group + "/command";
    group_pubs_[group] = create_publisher<aimdk_msgs::msg::JointCommandArray>(topic, qos);
  }
}

void HardwareRuntime::JointStateCallback(const std::string &group, ReceiveTopic topic,
                                         const aimdk_msgs::msg::JointStateArray::SharedPtr msg)
{
  ReceiveCallbackProbe debug_probe(receive_debug_.get(), topic);
  const long long now_us = NowUs();
  // Receive-path evidence, in the helper's required order: entry BEFORE the sensor lock, the
  // lock wait immediately after it, and the commit only after the sample is written and the
  // watchdog is marked.  Entry alone never marks safety freshness and never touches the sample.
  const CallbackTicket ticket = receive_diag_.OnCallbackEntry(topic, now_us);
  debug_probe.Mark(ReceiveDebug::SensorLock);
  // This group's OWN stream: the joint groups are streams 0..3, and the subscription that created
  // this callback carries the topic, so no group name is looked up here.
  const std::size_t stream = ReceiveTopicIndex(topic);
  std::lock_guard<std::mutex> lock(sensor_stream_mutex_[stream]);
  debug_probe.Mark(ReceiveDebug::Update);
  receive_diag_.OnLockAcquired(ticket, NowUs());
  const bool      stamp_valid = !(msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0);
  const long long stamp_us    = UsOfStamp(msg->header.stamp.sec, msg->header.stamp.nanosec);
  for (const auto &joint : msg->joints) {
    JointSample sample;
    sample.position  = joint.position;
    sample.velocity  = joint.velocity;
    sample.effort    = joint.effort;
    sample.error_code = joint.error_code;
    sample.source_stamp_valid = stamp_valid;
    sample.stamp_us  = stamp_us;
    sample.receive_mono_us = now_us;
    sensor_joints_[stream][joint.name] = sample;
  }
  safety_.MarkSensor(group, now_us / 1000LL);
  debug_probe.Mark(ReceiveDebug::DiagnosticCommit);
  receive_diag_.OnUpdateCommitted(ticket, stamp_valid, stamp_us, NowUs());
}

void HardwareRuntime::TorsoImuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  ReceiveCallbackProbe debug_probe(receive_debug_.get(), ReceiveTopic::kTorsoImu);
  const long long now_us = NowUs();
  const CallbackTicket ticket = receive_diag_.OnCallbackEntry(ReceiveTopic::kTorsoImu, now_us);
  debug_probe.Mark(ReceiveDebug::SensorLock);
  std::lock_guard<std::mutex> lock(sensor_stream_mutex_[kTorsoImuStream]);
  debug_probe.Mark(ReceiveDebug::Update);
  receive_diag_.OnLockAcquired(ticket, NowUs());
  sensor_torso_imu_.quat[0] = msg->orientation.w;
  sensor_torso_imu_.quat[1] = msg->orientation.x;
  sensor_torso_imu_.quat[2] = msg->orientation.y;
  sensor_torso_imu_.quat[3] = msg->orientation.z;
  sensor_torso_imu_.ang_vel[0] = msg->angular_velocity.x;
  sensor_torso_imu_.ang_vel[1] = msg->angular_velocity.y;
  sensor_torso_imu_.ang_vel[2] = msg->angular_velocity.z;
  sensor_torso_imu_.accel[0] = msg->linear_acceleration.x;
  sensor_torso_imu_.accel[1] = msg->linear_acceleration.y;
  sensor_torso_imu_.accel[2] = msg->linear_acceleration.z;
  sensor_torso_imu_.has = true;
  const bool stamp_valid = !(msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0);
  sensor_torso_imu_.source_stamp_valid = stamp_valid;
  sensor_torso_imu_.stamp_us = UsOfStamp(msg->header.stamp.sec, msg->header.stamp.nanosec);
  sensor_torso_imu_.receive_mono_us = now_us;
  safety_.MarkSensor("torso_imu", now_us / 1000LL);
  debug_probe.Mark(ReceiveDebug::DiagnosticCommit);
  receive_diag_.OnUpdateCommitted(ticket, stamp_valid, sensor_torso_imu_.stamp_us, NowUs());
}

void HardwareRuntime::ChestImuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  ReceiveCallbackProbe debug_probe(receive_debug_.get(), ReceiveTopic::kChestImu);
  const long long now_us = NowUs();
  const CallbackTicket ticket = receive_diag_.OnCallbackEntry(ReceiveTopic::kChestImu, now_us);
  debug_probe.Mark(ReceiveDebug::SensorLock);
  std::lock_guard<std::mutex> lock(sensor_stream_mutex_[kChestImuStream]);
  debug_probe.Mark(ReceiveDebug::Update);
  receive_diag_.OnLockAcquired(ticket, NowUs());
  sensor_chest_imu_.quat[0] = msg->orientation.w;
  sensor_chest_imu_.quat[1] = msg->orientation.x;
  sensor_chest_imu_.quat[2] = msg->orientation.y;
  sensor_chest_imu_.quat[3] = msg->orientation.z;
  sensor_chest_imu_.ang_vel[0] = msg->angular_velocity.x;
  sensor_chest_imu_.ang_vel[1] = msg->angular_velocity.y;
  sensor_chest_imu_.ang_vel[2] = msg->angular_velocity.z;
  sensor_chest_imu_.has = true;
  const bool stamp_valid = !(msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0);
  sensor_chest_imu_.source_stamp_valid = stamp_valid;
  sensor_chest_imu_.stamp_us = UsOfStamp(msg->header.stamp.sec, msg->header.stamp.nanosec);
  sensor_chest_imu_.receive_mono_us = now_us;
  // Requirement-scoped: only watch this topic when a loaded policy actually reads it, so a
  // robot that publishes it intermittently does not latch while the mode is unused.  Its
  // receive-path evidence is recorded either way.
  if (requires_torso_imu_) safety_.MarkSensor("chest_imu", now_us / 1000LL);
  debug_probe.Mark(ReceiveDebug::DiagnosticCommit);
  receive_diag_.OnUpdateCommitted(ticket, stamp_valid, sensor_chest_imu_.stamp_us, NowUs());
}

void HardwareRuntime::JoyCallback(const sensor_msgs::msg::Joy::SharedPtr msg)
{
  ReceiveCallbackProbe debug_probe(receive_debug_.get(), ReceiveTopic::kJoy);
  const long long now_us = NowUs();
  // /joy takes no sensor lock, so there is no lock wait to record.  The commit is recorded
  // after the watchdog mark, so "completed" means the same sample /joy freshness already saw.
  const CallbackTicket ticket = receive_diag_.OnCallbackEntry(ReceiveTopic::kJoy, now_us);
  last_joy_us_ = now_us;
  safety_.MarkJoy(now_us / 1000LL);
  debug_probe.Mark(ReceiveDebug::DiagnosticCommit);
  const bool stamp_valid = !(msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0);
  receive_diag_.OnUpdateCommitted(ticket, stamp_valid,
                                  UsOfStamp(msg->header.stamp.sec, msg->header.stamp.nanosec), NowUs());
}

void HardwareRuntime::CopySensorBoard(SensorBoard *out) const
{
  if (out == nullptr) return;
  out->joints.clear();
  // One lock at a time, in stream order.  A writer of stream N is blocked only while stream N is
  // copied, and no two stream locks are ever held together, so this can never deadlock with a
  // callback and can never make an IMU sample wait behind a joint copy.
  for (std::size_t stream = 0; stream < kSensorJointStreams; ++stream) {
    std::lock_guard<std::mutex> lock(sensor_stream_mutex_[stream]);
    out->joints.insert(sensor_joints_[stream].begin(), sensor_joints_[stream].end());
  }
  {
    std::lock_guard<std::mutex> lock(sensor_stream_mutex_[kTorsoImuStream]);
    const SensorImu &imu = sensor_torso_imu_;
    for (int i = 0; i < 4; ++i) out->quat[i] = imu.quat[i];
    for (int i = 0; i < 3; ++i) out->ang_vel[i] = imu.ang_vel[i];
    for (int i = 0; i < 3; ++i) out->accel[i] = imu.accel[i];
    out->has_imu                = imu.has;
    out->imu_source_stamp_valid = imu.source_stamp_valid;
    out->imu_stamp_us           = imu.stamp_us;
    out->imu_receive_mono_us    = imu.receive_mono_us;
  }
  {
    std::lock_guard<std::mutex> lock(sensor_stream_mutex_[kChestImuStream]);
    const SensorImu &imu = sensor_chest_imu_;
    for (int i = 0; i < 4; ++i) out->chest_quat[i] = imu.quat[i];
    for (int i = 0; i < 3; ++i) out->chest_ang_vel[i] = imu.ang_vel[i];
    out->has_chest_imu                = imu.has;
    out->chest_imu_source_stamp_valid = imu.source_stamp_valid;
    out->chest_imu_stamp_us           = imu.stamp_us;
    out->chest_imu_receive_mono_us    = imu.receive_mono_us;
  }
}

void HardwareRuntime::CopyJointStream(std::size_t stream, std::map<std::string, JointSample> *out) const
{
  if (out == nullptr) return;
  out->clear();
  if (stream >= kSensorJointStreams) return;
  std::lock_guard<std::mutex> lock(sensor_stream_mutex_[stream]);
  *out = sensor_joints_[stream];
}

bool HardwareRuntime::CopyJoint(const std::string &name, JointSample *out) const
{
  const auto stream_it = joint_stream_by_name_.find(name);
  if (stream_it == joint_stream_by_name_.end() || stream_it->second >= kSensorJointStreams) return false;
  // This name's own stream: no other stream's writer is affected by this read.
  std::lock_guard<std::mutex> lock(sensor_stream_mutex_[stream_it->second]);
  const auto it = sensor_joints_[stream_it->second].find(name);
  if (it == sensor_joints_[stream_it->second].end()) return false;
  if (out != nullptr) *out = it->second;
  return true;
}

HardwareRuntime::SensorImu HardwareRuntime::CopyTorsoImu() const
{
  std::lock_guard<std::mutex> lock(sensor_stream_mutex_[kTorsoImuStream]);
  return sensor_torso_imu_;
}

HardwareRuntime::SensorImu HardwareRuntime::CopyChestImu() const
{
  std::lock_guard<std::mutex> lock(sensor_stream_mutex_[kChestImuStream]);
  return sensor_chest_imu_;
}

bool HardwareRuntime::ReadTrackingAnchorOrientation(const AnchorContract &contract,
                                                    Eigen::Quaternionf *orientation,
                                                    std::string *error) const
{
  SensorBoard board;
  CopySensorBoard(&board);
  return ReadTrackingAnchorOrientation(board, contract, orientation, error);
}

bool HardwareRuntime::ReadTrackingAnchorOrientation(const SensorBoard &board,
                                                    const AnchorContract &contract,
                                                    Eigen::Quaternionf *orientation,
                                                    std::string *error) const
{
  const TrackingAnchor anchor = contract.anchor;
  const bool needs_torso_imu = anchor == TrackingAnchor::TORSO && contract.imu_source == ImuSource::TORSO;
  const bool needs_pelvis_imu = anchor != TrackingAnchor::NONE && !needs_torso_imu;

  // Each source fails closed on its own missing sensor: a torso-IMU contract is never
  // served the pelvis IMU, and never silently falls back to the waist-FK reconstruction.
  Eigen::Quaternionf pelvis_quat = Eigen::Quaternionf::Identity();
  if (needs_pelvis_imu) {
    if (!board.has_imu) {
      if (error) *error = "pelvis IMU has not been received yet";
      return false;
    }
    pelvis_quat = Eigen::Quaternionf(static_cast<float>(board.quat[0]),
                                     static_cast<float>(board.quat[1]),
                                     static_cast<float>(board.quat[2]),
                                     static_cast<float>(board.quat[3]));
  }
  Eigen::Quaternionf torso_quat = Eigen::Quaternionf::Identity();
  if (needs_torso_imu) {
    if (!board.has_chest_imu) {
      if (error) *error = "torso IMU (/aima/hal/imu/chest/state) has not been received yet";
      return false;
    }
    torso_quat = Eigen::Quaternionf(static_cast<float>(board.chest_quat[0]),
                                    static_cast<float>(board.chest_quat[1]),
                                    static_cast<float>(board.chest_quat[2]),
                                    static_cast<float>(board.chest_quat[3]));
  }

  Eigen::Vector3f waist_ypr = Eigen::Vector3f::Zero();
  const bool needs_waist_fk = anchor == TrackingAnchor::TORSO && !needs_torso_imu;
  if (needs_waist_fk) {
    static const char *const waist_names[] = {
        "waist_yaw_joint", "waist_pitch_joint", "waist_roll_joint"};
    for (int i = 0; i < 3; ++i) {
      const auto it = board.joints.find(waist_names[i]);
      if (it == board.joints.end()) {
        if (error) *error = std::string("tracking anchor needs measured joint '") + waist_names[i] + "'";
        return false;
      }
      waist_ypr(i) = static_cast<float>(it->second.position);
    }
  }
  // The torso-IMU branch never reads the waist joints; the pelvis branch never reads the
  // torso IMU. Both are contract-selected, not caller-selected.
  return ComputeMeasuredAnchorOrientation(contract, pelvis_quat, torso_quat, waist_ypr, orientation, error);
}

ReceiveSnapshot HardwareRuntime::CaptureReceiveDiagnostics()
{
  // Freshest real capture clock: both clocks are sampled HERE, at the capture instant.  The
  // monotonic value is never replaced by a clock read at some other point of the loop, and a
  // sensor message stamp is never used as a clock.  The source clock is the same this->now()
  // the measured-state assembly compares message stamps against.
  const long long now_mono_us   = NowUs();
  const long long source_now_us = this->now().nanoseconds() / 1000LL;
  return receive_diag_.Capture(now_mono_us, source_now_us);
}

void HardwareRuntime::EmitReceiveDiagnostics(const ReceiveSnapshot &snapshot, bool at_latch)
{
  // The snapshot already carries the exact sampled instant (now_mono_us).  emit_lag_us states
  // how much later this line is written, so a reader can place the sampled instant even for a
  // latch record that is emitted after the damping dispatch.  This is the only formatting and
  // the only write on the receive-diagnostics path.
  //
  // Destination: the run evidence file.  The periodic record is NOT written to the console.
  // One ~1.4 kB line per second made the interactive console unusable, and the operator reads
  // the run from evidence anyway.  The latch record stays on the console as a warning because
  // it is a one-off safety event, not a periodic one.
  const long long emit_lag_us = NowUs() - snapshot.now_mono_us;
  std::string line = "now_us=" + std::to_string(snapshot.now_mono_us) +
                     " src_us=" + std::to_string(snapshot.source_now_us) +
                     " emit_lag_us=" + std::to_string(emit_lag_us);
  for (size_t i = 0; i < kReceiveTopicCount; ++i) {
    const TopicDiagnostics &topic = snapshot.topics[i];
    line += " | ";
    line += ReceiveTopicName(static_cast<ReceiveTopic>(i));
    line += "[cb=" + std::to_string(topic.callback_count) +
            " done=" + std::to_string(topic.completion_count) +
            " in_flight=" + std::to_string(topic.in_flight) +
            " entry_us=" + std::to_string(topic.entry_age_us) +
            " entry_at=" + std::to_string(topic.last_entry_mono_us) +
            " done_at=" + std::to_string(topic.last_completion_mono_us) +
            " recv_us=" + std::to_string(topic.receipt_age_us) +
            " gap_us=" + std::to_string(topic.last_callback_gap_us) + "/" +
                std::to_string(topic.max_callback_gap_us) +
            " lock_us=" + std::to_string(topic.last_lock_wait_us) + "/" +
                std::to_string(topic.max_lock_wait_us) +
            " dur_us=" + std::to_string(topic.last_callback_duration_us) + "/" +
                std::to_string(topic.max_callback_duration_us) +
            " sdelta_us=" + std::to_string(topic.source_stamp_delta_us) +
            " stamp=" + SourceStampStateName(topic.stamp_state) +
            " age_us=" + std::to_string(topic.source_stamp_age_us) + "]";
  }
  if (at_latch) {
    // Durable copy of the same line, once per process, next to the latch event.  This one also
    // reaches the console: it fires once, and it marks a safety latch.
    evidence_.Event("receive_diagnostics", line);
    RCLCPP_WARN(this->get_logger(), "receive diagnostics at latch: %s", line.c_str());
    return;
  }
  // Periodic 1 Hz record: evidence file only.  Same event kind as the latch record, so a reader
  // can read both from events_<run>.jsonl in order.
  evidence_.Event("receive_diagnostics", line);
}
