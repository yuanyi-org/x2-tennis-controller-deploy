// Unit tests for the managed entry's candidate freshness gate
// (src/arbiter/candidate_gate.h). ROS-free and ORT-free; the gate is the pure
// tracker of the last ACTUALLY published candidate that ready-to-takeover,
// takeover-complete and release decisions are built on.
//
// Scenario under test (release review defect 3): a stale old published frame
// followed by a newly ACCEPTED but not-yet-published action must not satisfy
// readiness, and a frozen action stamp must never be refreshed.

#include <cstdint>
#include <cstdio>

#include "candidate_gate.h"
#include "test_support.h"

using x2_test::g_assertions;
using x2_test::g_failures;

int main()
{
  using x2::arbiter::CandidateFreshnessGate;

  // A candidate of generation 1 was published with an action stamp 200 ms old;
  // a NEW action is accepted at T0 but not yet published. Readiness for
  // generation 1 must stay false: the newest PUBLISHED candidate is stale.
  {
    const long long kT0 = 1'000'000;
    CandidateFreshnessGate gate;
    CHECK(!gate.valid());
    gate.RecordPublished(1, kT0 - 200'000);
    CHECK(gate.valid());
    CHECK(gate.last_generation() == 1);
    CHECK(!gate.ReadyFor(1, kT0, 60'000));
    CHECK(!gate.ReadyFor(1, kT0, 100'000));
  }

  // The new action reaches the wire 5 ms after acceptance: readiness holds for
  // the right generation only.
  {
    const long long kT0 = 2'000'000;
    CandidateFreshnessGate gate;
    gate.RecordPublished(1, kT0 - 200'000);
    gate.RecordPublished(1, kT0 - 5'000);
    CHECK(gate.ReadyFor(1, kT0, 60'000));
    CHECK(!gate.ReadyFor(2, kT0, 60'000));
  }

  // A frozen action stamp ages out; republishing never refreshes it.
  {
    const long long kT0 = 3'000'000;
    CandidateFreshnessGate gate;
    gate.RecordPublished(1, kT0);
    CHECK(gate.ReadyFor(1, kT0 + 50'000, 60'000));
    CHECK(!gate.ReadyFor(1, kT0 + 61'000, 60'000));
    CHECK(!gate.ReadyFor(1, kT0 + 500'000, 60'000));
  }

  // The release watermark uses the PUBLISHED stamp: only a strictly newer
  // published candidate unblocks the release, and it must still be fresh.
  {
    const long long kT0 = 4'000'000;
    CandidateFreshnessGate gate;
    gate.RecordPublished(1, kT0);
    const long long watermark = kT0;
    CHECK(gate.last_stamp_us() <= watermark);
    gate.RecordPublished(1, kT0 + 20'000);
    CHECK(gate.last_stamp_us() > watermark);
    CHECK(gate.ReadyFor(1, kT0 + 25'000, 60'000));
  }

  std::printf("arbiter_candidate_gate_tests: assertions=%d failures=%d\n",
              g_assertions, g_failures);
  return g_failures == 0 ? 0 : 1;
}
