// What the movement flag word means.
//
// GameHandler and MovementHandler each spelled these out against their own
// copy of the flags, seven predicates twice, which is one definition of
// "flying" in two places. They now both ask MovementInfo, and this pins what
// it answers.
//
// Nothing here raises when it is wrong. A predicate reading the wrong bit
// picks the wrong animation, or lets the ground checks run while the player is
// in the air, and the report that comes back is that the character sometimes
// swims through a hillside.
#include <catch_amalgamated.hpp>

#include "game/world_packets.hpp"

using wowee::game::MovementFlags;
using wowee::game::MovementInfo;

namespace {

MovementInfo withFlags(uint32_t flags) {
    MovementInfo info;
    info.flags = flags;
    return info;
}

constexpr uint32_t bit(MovementFlags f) { return static_cast<uint32_t>(f); }

}  // namespace

TEST_CASE("nothing set means none of them are true", "[movementflags]") {
    const MovementInfo info;
    CHECK_FALSE(info.isPlayerRooted());
    CHECK_FALSE(info.isGravityDisabled());
    CHECK_FALSE(info.isFeatherFalling());
    CHECK_FALSE(info.isWaterWalking());
    CHECK_FALSE(info.isHovering());
    CHECK_FALSE(info.isSwimming());
    CHECK_FALSE(info.isPlayerFlying());
}

TEST_CASE("each single-flag predicate reads its own bit", "[movementflags]") {
    CHECK(withFlags(bit(MovementFlags::ROOT)).isPlayerRooted());
    CHECK(withFlags(bit(MovementFlags::LEVITATING)).isGravityDisabled());
    CHECK(withFlags(bit(MovementFlags::FEATHER_FALL)).isFeatherFalling());
    CHECK(withFlags(bit(MovementFlags::WATER_WALK)).isWaterWalking());
    CHECK(withFlags(bit(MovementFlags::HOVER)).isHovering());
    CHECK(withFlags(bit(MovementFlags::SWIMMING)).isSwimming());
}

TEST_CASE("a predicate answers only for its own bit", "[movementflags]") {
    // Every other flag set, and each predicate still says no. This is what
    // catches a predicate pointed at the wrong constant: with one flag at a
    // time, a wrong bit that happens to be clear looks correct.
    const uint32_t everythingElse =
        ~(bit(MovementFlags::ROOT) | bit(MovementFlags::LEVITATING) |
          bit(MovementFlags::FEATHER_FALL) | bit(MovementFlags::WATER_WALK) |
          bit(MovementFlags::HOVER) | bit(MovementFlags::SWIMMING));
    const MovementInfo info = withFlags(everythingElse);

    CHECK_FALSE(info.isPlayerRooted());
    CHECK_FALSE(info.isGravityDisabled());
    CHECK_FALSE(info.isFeatherFalling());
    CHECK_FALSE(info.isWaterWalking());
    CHECK_FALSE(info.isHovering());
    CHECK_FALSE(info.isSwimming());
}

TEST_CASE("flying wants both flags, not either", "[movementflags]") {
    // CAN_FLY alone is permission: a player mounted on a flying mount and
    // standing on the ground has it. FLYING alone shows up mid-transition.
    // Either one on its own is not flying.
    CHECK_FALSE(withFlags(bit(MovementFlags::CAN_FLY)).isPlayerFlying());
    CHECK_FALSE(withFlags(bit(MovementFlags::FLYING)).isPlayerFlying());
    CHECK(withFlags(bit(MovementFlags::CAN_FLY) | bit(MovementFlags::FLYING))
              .isPlayerFlying());
}

TEST_CASE("predicates do not interfere with each other", "[movementflags]") {
    // Swimming while feather falling is a real combination, and reading one
    // must not depend on the other.
    const MovementInfo info = withFlags(bit(MovementFlags::SWIMMING) |
                                        bit(MovementFlags::FEATHER_FALL));
    CHECK(info.isSwimming());
    CHECK(info.isFeatherFalling());
    CHECK_FALSE(info.isPlayerFlying());
    CHECK_FALSE(info.isPlayerRooted());
}

// ── The heartbeat a standing player does not owe ────────────────────────────
//
// MaNGOS Zero, One and Two release the player's loot on any movement packet,
// so a heartbeat sent from a standstill closes the loot window. The original
// client sends none there. These pin which heartbeats still have to go.

using wowee::game::SentMovement;
using wowee::game::heartbeatRepeatsLastMovement;

namespace {

MovementInfo standingAt(float x, float y, float z, float o, uint32_t flags = 0) {
    MovementInfo info;
    info.x = x;
    info.y = y;
    info.z = z;
    info.orientation = o;
    info.flags = flags;
    return info;
}

SentMovement sentFrom(const MovementInfo& info) {
    return SentMovement{info.x, info.y, info.z, info.orientation, info.flags};
}

}  // namespace

TEST_CASE("a heartbeat from where the last packet left the player says nothing",
          "[movementflags][heartbeat]") {
    const MovementInfo now = standingAt(10.0f, 20.0f, 30.0f, 1.0f);
    CHECK(heartbeatRepeatsLastMovement(now, sentFrom(now)));
}

TEST_CASE("a state held while standing does not make the heartbeat due",
          "[movementflags][heartbeat]") {
    // Rooted, hovering, able to fly: all of them a standing player can be, and
    // the server heard each one in the packet that is being compared against.
    for (const MovementFlags f : {MovementFlags::ROOT, MovementFlags::HOVER,
                                  MovementFlags::CAN_FLY, MovementFlags::WATER_WALK,
                                  MovementFlags::WALKING}) {
        const MovementInfo now = standingAt(1.0f, 2.0f, 3.0f, 0.5f, bit(f));
        INFO("flag " << bit(f));
        CHECK(heartbeatRepeatsLastMovement(now, sentFrom(now)));
    }
}

TEST_CASE("a player under way always owes the heartbeat", "[movementflags][heartbeat]") {
    // Even with the position unchanged: running into a wall is still running.
    for (const MovementFlags f : {MovementFlags::FORWARD, MovementFlags::BACKWARD,
                                  MovementFlags::STRAFE_LEFT, MovementFlags::TURN_RIGHT,
                                  MovementFlags::FALLING, MovementFlags::SWIMMING,
                                  MovementFlags::DESCENDING}) {
        const MovementInfo now = standingAt(1.0f, 2.0f, 3.0f, 0.5f, bit(f));
        INFO("flag " << bit(f));
        CHECK_FALSE(heartbeatRepeatsLastMovement(now, sentFrom(now)));
    }
}

TEST_CASE("being moved with no flag to show for it is reported", "[movementflags][heartbeat]") {
    const MovementInfo sent = standingAt(10.0f, 20.0f, 30.0f, 1.0f);
    CHECK_FALSE(heartbeatRepeatsLastMovement(standingAt(10.5f, 20.0f, 30.0f, 1.0f), sentFrom(sent)));
    CHECK_FALSE(heartbeatRepeatsLastMovement(standingAt(10.0f, 19.5f, 30.0f, 1.0f), sentFrom(sent)));
    CHECK_FALSE(heartbeatRepeatsLastMovement(standingAt(10.0f, 20.0f, 30.2f, 1.0f), sentFrom(sent)));
}

TEST_CASE("turning on the spot is reported", "[movementflags][heartbeat]") {
    const MovementInfo sent = standingAt(10.0f, 20.0f, 30.0f, 1.0f);
    CHECK_FALSE(heartbeatRepeatsLastMovement(standingAt(10.0f, 20.0f, 30.0f, 1.5f), sentFrom(sent)));
}

TEST_CASE("the same facing a full turn apart is the same facing", "[movementflags][heartbeat]") {
    const float twoPi = 6.28318530717958647692f;
    const MovementInfo sent = standingAt(10.0f, 20.0f, 30.0f, 0.001f);
    CHECK(heartbeatRepeatsLastMovement(standingAt(10.0f, 20.0f, 30.0f, twoPi - 0.001f),
                                       sentFrom(sent)));
}

TEST_CASE("a flag the server has not heard is reported", "[movementflags][heartbeat]") {
    const MovementInfo sent = standingAt(10.0f, 20.0f, 30.0f, 1.0f);
    const MovementInfo now =
        standingAt(10.0f, 20.0f, 30.0f, 1.0f, bit(MovementFlags::WATER_WALK));
    CHECK_FALSE(heartbeatRepeatsLastMovement(now, sentFrom(sent)));
}
