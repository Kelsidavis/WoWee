// The heartbeats a client sends while the player stands, walks and is moved.
// See game_replay.hpp.
//
// WorldSession::HandleMoverRelocation in MaNGOS Zero, One and Two answers any
// movement packet from a player with loot open by SMSG_LOOT_RELEASE_RESPONSE,
// so a heartbeat sent from a standstill shuts the loot window. The original
// client sends none there.
#include <catch_amalgamated.hpp>

#include "game_replay.hpp"

#include <cstddef>

using replay::Session;
using wowee::game::Opcode;

namespace {

// Away from the origin of map 0, where a position is taken for a corrupt one
// and held back.
constexpr float kX = -8900.0f;
constexpr float kY = -120.0f;
constexpr float kZ = 82.0f;

// No create block: the harness writes those in WotLK's layout, and nothing
// here reads the player's fields.
void standAt(Session& s, float x, float y, float z) { s.handler().setPosition(x, y, z); }

std::size_t heartbeats(const Session& s) {
    return s.sent().of(Opcode::MSG_MOVE_HEARTBEAT).size();
}

// Frames at sixty a second, the way the client's loop calls update.
void runFor(Session& s, float seconds) {
    const int frames = static_cast<int>(seconds * 60.0f);
    for (int frame = 0; frame < frames; ++frame) s.handler().update(1.0f / 60.0f);
}

}  // namespace

TEST_CASE("a standing player tells the server where they are once", "[replay][heartbeat]") {
    for (const char* expansion : {"classic", "turtle", "tbc", "wotlk"}) {
        CAPTURE(expansion);
        Session s(expansion);
        standAt(s, kX, kY, kZ);
        runFor(s, 1.0f);
        // The server has heard nothing yet, so the first one is owed.
        CHECK(heartbeats(s) == 1);
        runFor(s, 10.0f);
        CHECK(heartbeats(s) == 1);
    }
}

TEST_CASE("a player moved with no key held is reported", "[replay][heartbeat]") {
    for (const char* expansion : {"classic", "turtle", "tbc", "wotlk"}) {
        CAPTURE(expansion);
        Session s(expansion);
        standAt(s, kX, kY, kZ);
        runFor(s, 3.0f);
        REQUIRE(heartbeats(s) == 1);
        // A lift, a slope, a knockback already landed: somewhere else, and no
        // movement flag to say how.
        s.handler().setPosition(kX + 3.0f, kY, kZ + 1.0f);
        runFor(s, 3.0f);
        CHECK(heartbeats(s) == 2);
    }
}

TEST_CASE("a player who turns on the spot is reported", "[replay][heartbeat]") {
    Session s;
    standAt(s, kX, kY, kZ);
    runFor(s, 3.0f);
    REQUIRE(heartbeats(s) == 1);
    s.handler().setOrientation(1.5f);
    runFor(s, 3.0f);
    CHECK(heartbeats(s) == 2);
}

TEST_CASE("a player under way keeps sending heartbeats", "[replay][heartbeat]") {
    // Classic and Turtle are left out: their send throttle measures the time
    // since the last movement packet on the wall clock, and three seconds of
    // frames run here in under a millisecond of it.
    for (const char* expansion : {"tbc", "wotlk"}) {
        CAPTURE(expansion);
        Session s(expansion);
        standAt(s, kX, kY, kZ);
        runFor(s, 1.0f);
        s.handler().sendMovement(Opcode::MSG_MOVE_START_FORWARD);
        const std::size_t before = heartbeats(s);
        float x = kX;
        for (int frame = 0; frame < 180; ++frame) {
            x += 7.0f / 60.0f;
            s.handler().setPosition(x, kY, kZ);
            s.handler().update(1.0f / 60.0f);
        }
        // Every half second for three seconds, give or take the frame it lands on.
        CHECK(heartbeats(s) - before >= 5);

        s.handler().sendMovement(Opcode::MSG_MOVE_STOP);
        const std::size_t stopped = heartbeats(s);
        runFor(s, 5.0f);
        // The stop said where they came to rest.
        CHECK(heartbeats(s) == stopped);
    }
}
