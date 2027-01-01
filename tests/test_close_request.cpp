// Closing the window on a character in the world (#243).
#include <catch_amalgamated.hpp>

#include "core/close_request.hpp"

using wowee::core::CloseRequest;
using namespace std::chrono_literals;

TEST_CASE("nothing closes a window nobody closed", "[close_request]") {
    CHECK_FALSE(CloseRequest{}.finished(CloseRequest::Clock::now(), false, 0.0f));
}

TEST_CASE("a close waits for the server's answer, and not for long", "[close_request]") {
    const CloseRequest::Clock::time_point start{};
    CloseRequest close;
    close.begin(start);
    CHECK(close.pending());
    CHECK_FALSE(close.finished(start + 100ms, true, 0.0f));  // not answered, or granted
    CHECK(close.finished(start + 100ms, false, 0.0f));       // logged out, or refused
    CHECK(close.finished(start + 100ms, true, 20.0f));       // twenty seconds
    CHECK(close.finished(start + 1000ms, true, 0.0f));       // no answer
}
