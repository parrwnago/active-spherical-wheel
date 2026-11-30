#include "encoder_math.h"

#include <assert.h>
#include <math.h>

static constexpr uint64_t STOP_MAX_US = 3000000;
static constexpr uint64_t STOP_MIN_US = 200000;
static constexpr uint32_t STOP_PERIODS = 3;

static void edge(encoder::EdgePeriodState &state, int direction, uint64_t timeUs) {
  state.validEdge(direction, timeUs, STOP_MAX_US, STOP_MIN_US, STOP_PERIODS);
}

static encoder::PeriodSpeed speed(const encoder::EdgePeriodState &state,
                                 uint64_t nowUs, int directionSign = 1) {
  return encoder::estimatePeriodSpeed(state.snapshot(), nowUs, 128, directionSign,
                                      STOP_MAX_US, STOP_MIN_US, STOP_PERIODS);
}

static void assertNear(double actual, double expected) {
  assert(fabs(actual - expected) < 1e-10);
}

static void testEdgeSpeed() {
  // All four positive/negative Gray edges, duplicates, and diagonal invalids.
  const int expectedDirection[16] = {0, 1, -1, 0, -1, 0, 0, 1,
                                     1, 0, 0, -1, 0, -1, 1, 0};
  for (uint8_t previous = 0; previous < 4; ++previous) {
    for (uint8_t current = 0; current < 4; ++current) {
      assert(encoder::grayDirection(previous, current) ==
             expectedDirection[previous * 4 + current]);
    }
  }

  encoder::EdgePeriodState stationary;
  assert(!speed(stationary, 10000000).valid);
  assert(speed(stationary, 10000000).edgeAgeUs == 0);
  assertNear(speed(stationary, 10000000).rpm, 0);

  // At 1 RPM edges are 468750 us apart, well beyond the 200 ms minimum.
  // Acquisition must allow the full 3 s bound while no period is known.
  encoder::EdgePeriodState forward;
  edge(forward, 1, 1000000);
  assert(!speed(forward, 1200000).valid);
  edge(forward, 1, 1468750);
  assert(speed(forward, 1468750).valid);
  assertNear(speed(forward, 1468750).rpm, 1);
  assertNear(speed(forward, 1468750, -1).rpm, -1);
  assert(forward.snapshot().periodUs == 468750);
  assert(encoder::adaptiveStopUs(468750, STOP_MAX_US, STOP_MIN_US, STOP_PERIODS) == 1406250);

  // Reports without an edge still retain the reciprocal speed during steady
  // motion. Continuous low speed must not be confused with the 20 ms window.
  uint64_t nextEdge = 1937500;
  for (uint64_t now = 1468750; now < 7000000; now += 20000) {
    while (nextEdge <= now) {
      edge(forward, 1, nextEdge);
      nextEdge += 468750;
    }
    assert(speed(forward, now).valid);
    assertNear(speed(forward, now).rpm, 1);
  }

  encoder::EdgePeriodState reverse;
  edge(reverse, -1, 1000000);
  edge(reverse, -1, 1468750);
  assertNear(speed(reverse, 1468750).rpm, -1);
  assertNear(speed(reverse, 1468750, -1).rpm, 1);

  // Fast motion stops within the 200 ms minimum. Before expiry, overdue edge
  // age causes conservative decay; this does not invent extra position ticks.
  encoder::EdgePeriodState fast;
  edge(fast, 1, 1000000);
  edge(fast, 1, 1010000);
  assertNear(speed(fast, 1020000).rpm, 46.875);
  assertNear(speed(fast, 1030000).rpm, 23.4375);
  assert(speed(fast, 1209999).valid);
  assert(!speed(fast, 1210000).valid);
  assertNear(speed(fast, 1210000).rpm, 0);
  // The first edge after adaptive expiry cannot bridge the stop as a period.
  edge(fast, 1, 1210000);
  assert(fast.snapshot().periodUs == 0 && !speed(fast, 1210000).valid);
  edge(fast, 1, 1220000);
  assertNear(speed(fast, 1220000).rpm, 46.875);

  // Slow 0.2 RPM acquisition and continuous motion operate near the cap.
  encoder::EdgePeriodState slow;
  edge(slow, 1, 1000000);
  edge(slow, 1, 3343750);
  assertNear(speed(slow, 3343750).rpm, 0.2);
  assert(encoder::adaptiveStopUs(2343750, STOP_MAX_US, STOP_MIN_US, STOP_PERIODS) == STOP_MAX_US);
  nextEdge = 5687500;
  for (uint64_t now = 3343750; now < 10000000; now += 20000) {
    while (nextEdge <= now) {
      edge(slow, 1, nextEdge);
      nextEdge += 2343750;
    }
    assert(speed(slow, now).valid);
    assertNear(speed(slow, now).rpm, 0.2);
  }
  const uint64_t lastSlowEdge = slow.snapshot().lastEdgeUs;
  assert(speed(slow, lastSlowEdge + STOP_MAX_US - 1).valid);
  assert(!speed(slow, lastSlowEdge + STOP_MAX_US).valid);

  // An interval equal to or above the maximum timeout only re-primes.
  encoder::EdgePeriodState tooSlow;
  edge(tooSlow, 1, 1000000);
  edge(tooSlow, 1, 4000000);
  assert(!speed(tooSlow, 4000000).valid);
  edge(tooSlow, 1, 7125000);
  assert(!speed(tooSlow, 7125000).valid);

  // Reversals and invalid observations remove an old direction immediately.
  encoder::EdgePeriodState changes;
  edge(changes, 1, 1000000);
  edge(changes, 1, 1100000);
  edge(changes, -1, 1200000);
  assert(!speed(changes, 1200000).valid && changes.snapshot().periodUs == 0);
  edge(changes, -1, 1300000);
  assertNear(speed(changes, 1300000).rpm, -4.6875);
  changes.invalidate();
  assert(changes.snapshot().lastEdgeUs == 1300000);
  assert(!speed(changes, 1350000).valid && speed(changes, 1350000).edgeAgeUs == 50000);
  edge(changes, -1, 1400000);
  assert(!speed(changes, 1400000).valid);
  edge(changes, -1, 1500000);
  assertNear(speed(changes, 1500000).rpm, -4.6875);
  assert(!speed(changes, 1499999).valid);  // Defend against an incoherent caller.

  // Relative zero changes position only; established physical speed survives.
  encoder::Position position;
  assert(position.observe(128, 15000));
  const double beforeZero = speed(changes, 1500000).rpm;
  position.zero();
  assert(position.relative(-1) == 0);
  assertNear(speed(changes, 1500000).rpm, beforeZero);
}

int main() {
  using encoder::modularDelta;
  assert(modularDelta(0U, UINT32_MAX) == 1);
  assert(modularDelta(UINT32_MAX, 0U) == -1);
  assert(modularDelta(UINT32_C(0x80000000), UINT32_C(0x7fffffff)) == 1);
  assert(modularDelta(UINT32_C(0x7fffffff), UINT32_C(0x80000000)) == -1);

  encoder::Position position;
  assert(position.observe(128, 15000));
  assert(position.relative(1) == 128 && position.relative(-1) == -128);
  assert(fabs(encoder::rpmFromDelta(128, 1000000, 128) - 60.0) < 1e-12);
  position.zero();
  assert(position.relative(1) == 0 && position.total() == 128);
  assert(position.observe(127, 15000));
  assert(position.relative(1) == -1 && position.relative(-1) == 1);

  // A pending high-limit callback temporarily moves a snapshot back by 30000.
  // It must be deferred, then the corrected snapshot preserves every count.
  assert(!position.observe(static_cast<uint32_t>(127 - 30000), 15000));
  assert(position.total() == 127);
  assert(position.observe(128, 15000));
  assert(position.total() == 128);

  // Repeated legal snapshots extend both signed and unsigned32 wrap into64.
  encoder::Position longRun;
  uint32_t sample = 0;
  int64_t expected = 0;
  for (unsigned i = 0; i < 500000; ++i) {
    sample += 10000;
    expected += 10000;
    assert(longRun.observe(sample, 15000));
  }
  assert(longRun.total() == INT64_C(5000000000));
  for (unsigned i = 0; i < 1000000; ++i) {
    sample -= 10000;
    expected -= 10000;
    assert(longRun.observe(sample, 15000));
  }
  assert(longRun.total() == expected && expected == -INT64_C(5000000000));
  assert(encoder::rpmFromDelta(-32, 250000, 128) == -60.0);
  assert(encoder::rpmFromDelta(0, 0, 128) == 0.0);
  assert(encoder::motionDirection(-1) == -1);
  assert(encoder::motionDirection(0) == 0);
  assert(encoder::motionDirection(1) == 1);
  testEdgeSpeed();
}
