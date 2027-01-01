#pragma once

#include <chrono>

namespace wowee::core {

/// The window being closed on a character in the world.
///
/// The server is asked for a logout first. Where it grants one at once - in an
/// inn or a city - the character is gone with the window, instead of standing
/// there until the server notices the connection is. Where it wants twenty
/// seconds, refuses or does not answer, the window closes without waiting.
class CloseRequest {
public:
    using Clock = std::chrono::steady_clock;
    static constexpr std::chrono::milliseconds kAnswerWait{1000};

    void begin(Clock::time_point now) {
        pending_ = true;
        deadline_ = now + kAnswerWait;
    }
    [[nodiscard]] bool pending() const { return pending_; }

    /// Whether to close now, from the logout as it stands.
    [[nodiscard]] bool finished(Clock::time_point now, bool loggingOut, float countdown) const {
        return pending_ && (!loggingOut || countdown > 0.0f || now >= deadline_);
    }

private:
    bool pending_ = false;
    Clock::time_point deadline_{};
};

} // namespace wowee::core
