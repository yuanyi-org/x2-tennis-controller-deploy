#pragma once

// ROS-free tracker of the last ACTUALLY PUBLISHED complete candidate, used by
// the managed entry to gate ready-to-takeover / takeover-complete / release on
// the published stream itself rather than on independent facts (a fresh
// accepted action plus some earlier frame). All stamps are the ORIGINAL action
// acceptance times (monotonic microseconds) as published on the wire; nothing
// here ever refreshes or extends a stamp.
//
// Threading: RecordPublished() is called by the publisher under its publish
// mutex; the readers are the protocol thread. The members are plain because
// the caller's mutex serializes both sides; a standalone unit test drives the
// same sequence single-threaded.

#include <cstdint>

namespace x2::arbiter {

class CandidateFreshnessGate {
 public:
  /// Record the candidate that was just handed to the publisher: its
  /// generation and the ORIGINAL action stamp it carries. `stamp_us` must be
  /// the accepted-action time the frame was published with (never the publish
  /// time when the frame republishes an unchanged action).
  void RecordPublished(std::uint64_t generation, long long stamp_us) {
    last_generation_ = generation;
    last_stamp_us_ = stamp_us;
    valid_ = stamp_us > 0;
  }

  /// True iff the newest published complete candidate belongs to `generation`
  /// and its original action stamp is within `max_age_us` of `now_us`. A stale
  /// published frame never satisfies this even when a newer action has been
  /// accepted but not yet published, and a frozen stamp ages out.
  bool ReadyFor(std::uint64_t generation, long long now_us,
                long long max_age_us) const {
    if (!valid_ || last_generation_ != generation) return false;
    if (last_stamp_us_ <= 0 || now_us < last_stamp_us_) return false;
    return now_us - last_stamp_us_ <= max_age_us;
  }

  bool valid() const { return valid_; }
  std::uint64_t last_generation() const { return last_generation_; }
  long long last_stamp_us() const { return last_stamp_us_; }

 private:
  bool valid_{false};
  std::uint64_t last_generation_{0};
  long long last_stamp_us_{0};
};

}  // namespace x2::arbiter
