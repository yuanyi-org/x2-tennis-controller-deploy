#pragma once

// Narrow, default-off integration seam for the Arbiter candidate-only entry.
//
// The native entries (x2_rl_deploy_controller --hardware/--simulation/--observe-only and
// the aarch64 launcher) never install a bridge: every hook below is inert without one and
// their behaviour is byte-identical to the frozen main. When a bridge IS installed the
// runtime keeps its whole business core (config load, policy manager, pipelines, safety
// watchdogs, evidence, console key semantics) and only changes the two edges an Arbiter
// integration is allowed to change:
//   * the HAL namespace the FEEDBACK subscriptions use (sim vs hardware), and
//   * the destination of the final composed joint command, which becomes an Arbiter
//     candidate ControlCommand instead of the /aima/hal/.../command publishers.
// A bridged runtime constructs ZERO HAL command publishers and never asks for
// Develop_MC: the arbiter stays the only HAL command publisher and AimDK owner.

#include <string>

#include "x2_rl_deploy_controller/command_composition.h"

namespace x2::arbiter {

class RuntimeBridge {
 public:
  virtual ~RuntimeBridge() = default;

  /// HAL topic namespace for the feedback subscriptions: "/aima/hal" on hardware,
  /// "/x2_sim/hal" under the Arbiter simulator. Chosen from the managed entry's
  /// --sim/--real argument, never from the config file.
  virtual std::string HalTopicPrefix() const = 0;

  /// Receive the exact composed command the native entry would have published to HAL
  /// (post joint-lock, post torque-ceiling projection, dispatch groups in AimDK order).
  /// Called from the 500 Hz control thread; must not throw.
  virtual void PublishComposed(const CommandComposition &composition) = 0;
};

}  // namespace x2::arbiter
