// Which animation a creature, another player or a mount moves with (#230, #231).
#include <catch_amalgamated.hpp>

#include "game/world_packets.hpp"
#include "rendering/animation/unit_locomotion_anim.hpp"

#include <set>

namespace anim = wowee::rendering::anim;
using wowee::game::MovementFlags;
using wowee::rendering::UnitLocomotion;

namespace {

uint32_t pick(const UnitLocomotion& unit, const std::set<uint32_t>& model) {
    return wowee::rendering::unitLocomotionAnimation(
        unit, [&](uint32_t id) { return model.count(id) > 0; });
}

// What the 3.3.5 models of these names ship.
const std::set<uint32_t> kWolf = {anim::STAND, anim::WALK, anim::RUN, anim::SWIM_IDLE, anim::SWIM};
const std::set<uint32_t> kGryphon = {anim::STAND, anim::WALK, anim::RUN, anim::FLY_FORWARD};
const std::set<uint32_t> kGryphonMount = {anim::STAND, anim::WALK, anim::RUN, anim::FLY_FORWARD,
                                          anim::HOVER};
const std::set<uint32_t> kDragon = {anim::STAND, anim::WALK, anim::RUN, anim::FLY_STAND,
                                    anim::FLY_WALK, anim::FLY_RUN};

}  // namespace

TEST_CASE("on the ground a unit stands, walks or runs", "[locomotion_anim]") {
    CHECK(pick({}, kWolf) == anim::STAND);
    CHECK(pick({.moving = true}, kWolf) == anim::RUN);
    CHECK(pick({.moving = true, .walking = true}, kWolf) == anim::WALK);
    CHECK(pick({.walking = true}, kWolf) == anim::STAND);
    CHECK(pick({.moving = true, .walking = true}, {anim::STAND, anim::RUN}) == anim::RUN);
}

TEST_CASE("in water it swims if it can", "[locomotion_anim]") {
    CHECK(pick({.swimming = true}, kWolf) == anim::SWIM_IDLE);
    CHECK(pick({.moving = true, .swimming = true}, kWolf) == anim::SWIM);
    CHECK(pick({.swimming = true}, kGryphon) == anim::STAND);
    CHECK(pick({.moving = true, .swimming = true}, kGryphon) == anim::RUN);
}

TEST_CASE("in the air it uses the flight its model has", "[locomotion_anim]") {
    CHECK(pick({.flying = true}, kGryphonMount) == anim::HOVER);
    CHECK(pick({.moving = true, .flying = true}, kGryphonMount) == anim::FLY_FORWARD);
    CHECK(pick({.flying = true}, kGryphon) == anim::FLY_FORWARD);
    CHECK(pick({.flying = true}, kDragon) == anim::FLY_STAND);
    CHECK(pick({.moving = true, .flying = true}, kDragon) == anim::FLY_RUN);
    CHECK(pick({.moving = true, .walking = true, .flying = true}, kDragon) == anim::FLY_WALK);
    CHECK(pick({.flying = true}, kWolf) == anim::STAND);
    CHECK(pick({.moving = true, .flying = true}, kWolf) == anim::RUN);
}

TEST_CASE("a creature is held up by any of the flight flags, a player by flight alone",
          "[locomotion_anim]") {
    for (const auto flag : {MovementFlags::FLYING, MovementFlags::CAN_FLY,
                            MovementFlags::LEVITATING, MovementFlags::HOVER}) {
        const auto bit = static_cast<uint32_t>(flag);
        CAPTURE(bit);
        CHECK((wowee::game::airborneMoveFlags(true, false) & bit) != 0);
        CHECK(((wowee::game::airborneMoveFlags(false, false) & bit) != 0) ==
              (flag == MovementFlags::FLYING));
    }
    // Vanilla's bit for being aboard a transport.
    CHECK((wowee::game::airborneMoveFlags(true, true) & 0x02000000u) == 0);
    CHECK(wowee::game::airborneMoveFlags(false, true) == 0);
}
