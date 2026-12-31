#pragma once

#include "rendering/animation/animation_ids.hpp"

#include <cstdint>
#include <initializer_list>

namespace wowee::rendering {

/// How a creature, another player or a mount is getting about.
struct UnitLocomotion {
    bool moving = false;
    bool walking = false;
    bool swimming = false;
    bool flying = false;
};

/// The animation for it, out of those the model ships.
///
/// Models fly in two vocabularies. Mounts and flight-path beasts have Fly and
/// Hover; creatures that fight in the air have a flying version of each ground
/// pose, and the Wyrmrest drakes have only those. `has(id)` answers whether the
/// model carries one.
template <typename HasFn>
uint32_t unitLocomotionAnimation(const UnitLocomotion& unit, HasFn&& has) {
    const auto first = [&](std::initializer_list<uint32_t> ids) {
        for (const uint32_t id : ids) {
            if (has(id)) return id;
        }
        return *(ids.end() - 1);
    };
    if (unit.flying) {
        if (!unit.moving) return first({anim::HOVER, anim::FLY_STAND, anim::FLY_FORWARD, anim::STAND});
        if (unit.walking) {
            return first({anim::FLY_FORWARD, anim::FLY_WALK, anim::FLY_RUN, anim::WALK, anim::RUN});
        }
        return first({anim::FLY_FORWARD, anim::FLY_RUN, anim::FLY_WALK, anim::RUN});
    }
    if (unit.swimming) {
        return unit.moving ? first({anim::SWIM, anim::RUN}) : first({anim::SWIM_IDLE, anim::STAND});
    }
    if (!unit.moving) return anim::STAND;
    return unit.walking ? first({anim::WALK, anim::RUN}) : anim::RUN;
}

} // namespace wowee::rendering
