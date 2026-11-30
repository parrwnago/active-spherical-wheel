#pragma once

#include <stdint.h>

namespace encoder {

#if defined(__GNUC__)
#define ENCODER_ALWAYS_INLINE inline __attribute__((always_inline))
#else
#define ENCODER_ALWAYS_INLINE inline
#endif

// No lookup table: this function is also called from an IRAM GPIO ISR.
// AB is A<<1|B. Duplicate and invalid diagonal observations return zero.
ENCODER_ALWAYS_INLINE int grayDirection(uint8_t previous, uint8_t current) {
  const uint8_t changed = previous ^ current;
  return changed == 1U || changed == 2U
             ? ((((previous >> 1) ^ current) & 1U) ? 1 : -1)
             : 0;
}

struct EdgePeriodSnapshot {
  uint64_t lastEdgeUs;
  uint64_t periodUs;
  int rawDirection;
  bool everHadEdge;
};

ENCODER_ALWAYS_INLINE uint64_t adaptiveStopUs(uint64_t periodUs, uint64_t maximumUs,
                                             uint64_t minimumUs, uint32_t periods) {
  const uint64_t scaled = periods == 0 || periodUs > maximumUs / periods
                              ? maximumUs
                              : periodUs * periods;
  const uint64_t bounded = scaled > minimumUs ? scaled : minimumUs;
  return bounded < maximumUs ? bounded : maximumUs;
}

// Shared ISR state contains integers only. The caller protects every access
// with its ISR/task critical section. Always-inline methods stay in the ISR's
// instruction RAM; snapshots and floating-point estimation run in the task.
struct EdgePeriodState {
  uint64_t lastEdgeUs = 0;
  uint64_t periodUs = 0;
  int rawDirection = 0;
  bool havePreviousEdge = false;
  bool everHadEdge = false;

  ENCODER_ALWAYS_INLINE void invalidate() volatile {
    periodUs = 0;
    rawDirection = 0;
    havePreviousEdge = false;
    // Preserve the timestamp of the last VALID adjacent edge for diagnostics.
  }

  ENCODER_ALWAYS_INLINE void validEdge(int direction, uint64_t timeUs,
                                       uint64_t stopTimeoutUs, uint64_t stopMinimumUs,
                                       uint32_t stopPeriods) volatile {
    const uint64_t previousTime = lastEdgeUs;
    const uint64_t elapsed = timeUs >= previousTime ? timeUs - previousTime : 0;
    const uint64_t previousPeriod = periodUs;
    // Priming has no cadence yet: allow the full cap to acquire slow motion.
    // Once acquired, an edge after adaptive expiry starts a fresh interval.
    const uint64_t historyTimeout = previousPeriod > 0
        ? adaptiveStopUs(previousPeriod, stopTimeoutUs, stopMinimumUs, stopPeriods)
        : stopTimeoutUs;
    periodUs = havePreviousEdge && rawDirection == direction && elapsed > 0 &&
                       elapsed < historyTimeout && elapsed < stopTimeoutUs
                   ? elapsed
                   : 0;
    rawDirection = direction;
    lastEdgeUs = timeUs;
    havePreviousEdge = true;
    everHadEdge = true;
  }

  EdgePeriodSnapshot snapshot() const volatile {
    return {lastEdgeUs, periodUs, rawDirection, everHadEdge};
  }
};

struct PeriodSpeed {
  double rpm;
  uint64_t edgeAgeUs;
  bool valid;
};

inline PeriodSpeed estimatePeriodSpeed(const EdgePeriodSnapshot &edges, uint64_t nowUs,
                                      uint32_t countsPerRev, int directionSign,
                                      uint64_t stopTimeoutUs, uint64_t stopMinimumUs,
                                      uint32_t stopPeriods) {
  const bool timestampValid = edges.everHadEdge && nowUs >= edges.lastEdgeUs;
  const uint64_t age = timestampValid ? nowUs - edges.lastEdgeUs : 0;
  const bool valid = timestampValid && edges.rawDirection != 0 && edges.periodUs > 0 &&
                     edges.periodUs < stopTimeoutUs &&
                     age < adaptiveStopUs(edges.periodUs, stopTimeoutUs,
                                           stopMinimumUs, stopPeriods);
  if (!valid) {
    return {0.0, age, false};
  }
  // Hold the measured reciprocal speed until the next edge is overdue, then
  // decay with age. A finite timeout makes a stationary wheel report zero.
  const uint64_t denominator = edges.periodUs > age ? edges.periodUs : age;
  const double rpm = directionSign * edges.rawDirection * 60000000.0 /
                     (static_cast<double>(countsPerRev) * denominator);
  return {rpm, age, true};
}

#undef ENCODER_ALWAYS_INLINE

// Decode a modulo-2^32 difference without a signed overflow or an
// implementation-defined unsigned-to-signed conversion.
inline int64_t modularDelta(uint32_t current, uint32_t previous) {
  const uint32_t difference = current - previous;
  return difference <= INT32_MAX ? static_cast<int64_t>(difference)
                                 : static_cast<int64_t>(difference) - (INT64_C(1) << 32);
}

class Position {
 public:
  bool observe(uint32_t current, int64_t maximumDelta) {
    const int64_t delta = modularDelta(current, previous_);
    // A PCNT limit reset can be visible before its watch ISR has run.
    // Retry this snapshot without moving the baseline; do not discard counts.
    if (delta <= -maximumDelta || delta >= maximumDelta) {
      return false;
    }
    total_ += delta;
    previous_ = current;
    return true;
  }

  void zero() { origin_ = total_; }
  int64_t total() const { return total_; }
  int64_t relative(int directionSign) const { return (total_ - origin_) * directionSign; }

 private:
  uint32_t previous_ = 0;
  int64_t total_ = 0;
  int64_t origin_ = 0;
};

inline double rpmFromDelta(int64_t delta, uint64_t elapsedUs, uint32_t countsPerRev) {
  return elapsedUs == 0 ? 0.0 : static_cast<double>(delta) * 60000000.0 /
                                   (static_cast<double>(countsPerRev) * elapsedUs);
}

inline int motionDirection(int64_t delta) { return (delta > 0) - (delta < 0); }

}  // namespace encoder
