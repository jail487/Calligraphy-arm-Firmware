#include "motion_feedback_guard.hpp"
#include <cassert>
#include <limits>

int main() {
    MotionFeedbackGuard guard;
    float target[3] = {90.0f, 134.0f, 90.0f};
    float measured[3] = {90.0f, 134.0f, 90.0f};
    float rpm[3] = {0.0f, 0.0f, 0.0f};
    assert(guard.update(target, measured, rpm, 7, 0.001f));
    // Recorded oscillation: 188 deg/s exceeds the 60 deg/s trip.
    measured[1] = 126.62f; rpm[1] = -188.1f / 6.0f;
    assert(!guard.update(target, measured, rpm, 7, 0.001f));
    guard.reset(); rpm[1] = 0.0f; measured[1] = 120.0f;
    assert(!guard.update(target, measured, rpm, 7, 0.001f));
    // A frozen encoder with persistent 4-degree error trips after 1.5 s.
    guard.reset(); measured[1] = 130.0f;
    for (int i = 0; i < 149; ++i) assert(guard.update(target, measured, rpm, 7, 0.01f));
    assert(!guard.update(target, measured, rpm, 7, 0.03f));
    // Progress and disabling an axis reset the independent stall timer.
    guard.reset();
    for (int i = 0; i < 100; ++i) assert(guard.update(target, measured, rpm, 7, 0.01f));
    measured[1] += 0.2f;
    for (int i = 0; i < 100; ++i) assert(guard.update(target, measured, rpm, 7, 0.01f));
    assert(guard.update(target, measured, rpm, 5, 0.01f));
    for (int i = 0; i < 100; ++i) assert(guard.update(target, measured, rpm, 7, 0.01f));
    guard.reset(); measured[1] = std::numeric_limits<float>::quiet_NaN();
    assert(!guard.update(target, measured, rpm, 7, 0.001f));
    assert(guard.update(target, measured, rpm, 5, 0.001f));
    // A commanded stationary axis is still monitored when enabled.
    guard.reset(); measured[1] = 134.0f; rpm[0] = 11.0f;
    assert(!guard.update(target, measured, rpm, 7, 0.001f));
    guard.reset(); rpm[0] = 0.0f; measured[0] = 104.0f;
    assert(!guard.update(target, measured, rpm, 7, 0.001f));
    // Typical 30 deg/s requested motion, including acceleration and stop.
    guard.reset(); measured[0] = 90.0f;
    for (int i = 0; i < 300; ++i) {
        float speed = i < 100 ? i * 0.3f : (i < 200 ? 30.0f : (300 - i) * 0.3f);
        target[0] += speed * 0.001f;
        measured[0] = target[0] - 0.2f;
        rpm[0] = speed / 6.0f;
        assert(guard.update(target, measured, rpm, 7, 0.001f));
    }
    assert(!guard.update(target, measured, rpm, 0, 0.0f));
    return 0;
}
