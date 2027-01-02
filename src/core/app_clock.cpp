#include "core/app_clock.hpp"

#include <atomic>
#include <chrono>

namespace wowee::core {

namespace {
// Only a test harness or a picture test sets these. Atomic, because a worker
// thread may be reading the clock.
//
// Added to every reading, so a --tick loop can move "now" forward without
// waiting on real time.
std::atomic<double> testClockOffset{0.0};
// Set by setTestClock: only the offset counts, not real time.
std::atomic<bool> testClockStopped{false};
}  // namespace

double appTimeSeconds() {
    if (testClockStopped) return testClockOffset;
    using clock = std::chrono::steady_clock;
    // Fixed on the first call, so every later caller measures from the same
    // point however late it starts asking.
    static const clock::time_point start = clock::now();
    return std::chrono::duration<double>(clock::now() - start).count()
         + testClockOffset;
}

void advanceTestClock(double seconds) {
    // Not +=, which older standard libraries lack for an atomic double. Only
    // one thread ever moves the clock.
    testClockOffset = testClockOffset + seconds;
}

void setTestClock(double seconds) {
    testClockOffset = seconds;
    testClockStopped = true;
}

bool isTestClockStopped() { return testClockStopped; }

} // namespace wowee::core
