#ifndef MOTION_FEEDBACK_GUARD_HPP
#define MOTION_FEEDBACK_GUARD_HPP

#include <cmath>
#include <cstdint>

// Conservative provisional limits for the physical position-control path.
// This independent MCU guard does not replace a physical emergency stop.
class MotionFeedbackGuard {
public:
    static constexpr float MAX_TRACKING_ERROR_DEG = 10.0f;
    static constexpr float MAX_FEEDBACK_SPEED_DEG_S = 60.0f;
    static constexpr float STALL_ERROR_DEG = 3.0f;
    static constexpr float STALL_PROGRESS_DEG = 0.1f;
    static constexpr float STALL_TIMEOUT_S = 1.5f;

    MotionFeedbackGuard() { reset(); }

    void reset() {
        for (unsigned i = 0; i < 3; ++i) {
            tracking_stall_[i] = false;
            anchor_deg_[i] = 0.0f;
            stalled_s_[i] = 0.0f;
        }
    }

    // expected and measured are degrees; measured_rpm is joint/output RPM.
    bool update(const float expected[3], const float measured[3],
                const float measured_rpm[3], uint8_t enabled_mask, float dt_s) {
        if (!std::isfinite(dt_s) || dt_s <= 0.0f) return false;
        for (unsigned i = 0; i < 3; ++i) {
            if ((enabled_mask & (1U << i)) == 0U) {
                tracking_stall_[i] = false;
                stalled_s_[i] = 0.0f;
                continue;
            }
            if (!std::isfinite(expected[i]) || !std::isfinite(measured[i]) ||
                !std::isfinite(measured_rpm[i])) return false;
            const float error_deg = std::fabs(expected[i] - measured[i]);
            if (error_deg > MAX_TRACKING_ERROR_DEG ||
                std::fabs(measured_rpm[i]) * 6.0f > MAX_FEEDBACK_SPEED_DEG_S) return false;
            if (error_deg <= STALL_ERROR_DEG) {
                tracking_stall_[i] = false;
                stalled_s_[i] = 0.0f;
            } else if (!tracking_stall_[i]) {
                tracking_stall_[i] = true;
                anchor_deg_[i] = measured[i];
                stalled_s_[i] = 0.0f;
            } else if (std::fabs(measured[i] - anchor_deg_[i]) >= STALL_PROGRESS_DEG) {
                anchor_deg_[i] = measured[i];
                stalled_s_[i] = 0.0f;
            } else {
                stalled_s_[i] += dt_s;
                if (stalled_s_[i] >= STALL_TIMEOUT_S) return false;
            }
        }
        return true;
    }

private:
    bool tracking_stall_[3];
    float anchor_deg_[3];
    float stalled_s_[3];
};

#endif
