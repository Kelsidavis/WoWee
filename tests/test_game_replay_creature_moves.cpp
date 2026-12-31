// What the renderer is told about how a creature moves and what it rides
// (#230, #231, #235). See game_replay.hpp.
#include <catch_amalgamated.hpp>

#include "game_replay.hpp"
#include "game/entity.hpp"

#include <memory>
#include <utility>
#include <vector>

using replay::Session;
using replay::UpdateObject;
using wowee::game::MovementFlags;
using wowee::game::ObjectType;
using wowee::game::Opcode;
using wowee::game::UF;

namespace {

constexpr uint64_t kMob = 0xF130000000000123ull;
constexpr uint32_t kWalking = static_cast<uint32_t>(MovementFlags::WALKING);
constexpr uint32_t kFlying = static_cast<uint32_t>(MovementFlags::FLYING);
constexpr uint32_t kSwimming = static_cast<uint32_t>(MovementFlags::SWIMMING);

// The creature's flags as the client keeps them: each report changes only the
// bits it speaks for.
struct Flags {
    uint32_t value = 0;
    explicit Flags(Session& s) {
        s.handler().setUnitMoveFlagsCallback([this](uint64_t guid, uint32_t flags, uint32_t mask) {
            if (guid == kMob) value = (value & ~mask) | (flags & mask);
        });
    }
};

void spawnMob(Session& s, UpdateObject::Fields fields = {}) {
    fields[UF::UNIT_FIELD_HEALTH] = 100;
    s.receive(UpdateObject().create(kMob, ObjectType::UNIT, fields));
}

// MoveSplineInit::Launch through PacketBuilder::WriteMonsterMove, one point.
wowee::network::Packet monsterMove(uint32_t splineFlags) {
    wowee::network::Packet p(wowee::game::wireOpcode(Opcode::SMSG_MONSTER_MOVE));
    p.writePackedGuid(kMob);
    p.writeUInt8(0);
    p.writeFloat(0.0f); p.writeFloat(0.0f); p.writeFloat(0.0f);
    p.writeUInt32(1);
    p.writeUInt8(0);
    p.writeUInt32(splineFlags);
    p.writeUInt32(4000);
    p.writeUInt32(1);
    p.writeFloat(10.0f); p.writeFloat(0.0f); p.writeFloat(0.0f);
    return p;
}

// PacketBuilder::WriteStopMovement.
wowee::network::Packet monsterStop() {
    wowee::network::Packet p(wowee::game::wireOpcode(Opcode::SMSG_MONSTER_MOVE));
    p.writePackedGuid(kMob);
    p.writeUInt8(0);
    p.writeFloat(1.0f); p.writeFloat(0.0f); p.writeFloat(0.0f);
    p.writeUInt32(2);
    p.writeUInt8(1);
    return p;
}

wowee::network::Packet splineState(Opcode opcode) {
    wowee::network::Packet p(wowee::game::wireOpcode(opcode));
    p.writePackedGuid(kMob);
    return p;
}

}  // namespace

TEST_CASE("a path marked walk is walked, and the next one run", "[replay]") {
    Session s;
    spawnMob(s);
    Flags flags(s);
    s.receive(monsterMove(0x1000));
    CHECK(flags.value == kWalking);
    s.receive(monsterStop());
    CHECK(flags.value == kWalking);
    s.receive(monsterMove(0));
    CHECK(flags.value == 0);
}

TEST_CASE("a path marked flying is flown, and swimming is left alone", "[replay]") {
    Session s;
    spawnMob(s);
    Flags flags(s);
    s.receive(splineState(Opcode::SMSG_SPLINE_MOVE_START_SWIM));
    s.receive(monsterMove(0x2000));
    CHECK(flags.value == (kFlying | kSwimming));
    s.receive(monsterMove(0));
    CHECK(flags.value == kSwimming);
}

TEST_CASE("gravity off and hover hold a creature up until they end", "[replay]") {
    Session s;
    spawnMob(s);
    Flags flags(s);
    s.receive(splineState(Opcode::SMSG_SPLINE_MOVE_GRAVITY_DISABLE));
    CHECK(flags.value == static_cast<uint32_t>(MovementFlags::LEVITATING));
    s.receive(monsterMove(0));
    CHECK(flags.value == static_cast<uint32_t>(MovementFlags::LEVITATING));
    s.receive(splineState(Opcode::SMSG_SPLINE_MOVE_SET_HOVER));
    s.receive(splineState(Opcode::SMSG_SPLINE_MOVE_GRAVITY_ENABLE));
    CHECK(flags.value == static_cast<uint32_t>(MovementFlags::HOVER));
    s.receive(splineState(Opcode::SMSG_SPLINE_MOVE_UNSET_HOVER));
    CHECK(flags.value == 0);
}

TEST_CASE("the fly animation tier puts a creature in the air", "[replay]") {
    Session s;
    spawnMob(s, {{UF::UNIT_FIELD_BYTES_1, 3u << 24}});
    const auto mob = std::dynamic_pointer_cast<wowee::game::Unit>(
        s.handler().getEntityManager().getEntity(kMob));
    REQUIRE(mob);
    CHECK(mob->hasAirborneAnimTier());
    s.receive(UpdateObject().values(kMob, {{UF::UNIT_FIELD_BYTES_1, 0}}));
    CHECK_FALSE(mob->hasAirborneAnimTier());
    s.receive(UpdateObject().values(kMob, {{UF::UNIT_FIELD_BYTES_1, 1u << 24}}));
    CHECK_FALSE(mob->hasAirborneAnimTier());
}

TEST_CASE("a creature's mount is shown, changed and taken away", "[replay]") {
    Session s;
    std::vector<std::pair<uint64_t, uint32_t>> mounts;
    s.handler().setOtherUnitMountCallback(
        [&](uint64_t guid, uint32_t displayId) { mounts.emplace_back(guid, displayId); });
    spawnMob(s, {{UF::UNIT_FIELD_MOUNTDISPLAYID, 17719}});
    s.receive(UpdateObject().values(kMob, {{UF::UNIT_FIELD_MOUNTDISPLAYID, 17719}}));
    s.receive(UpdateObject().values(kMob, {{UF::UNIT_FIELD_MOUNTDISPLAYID, 0}}));
    CHECK(mounts == std::vector<std::pair<uint64_t, uint32_t>>{{kMob, 17719}, {kMob, 0}});
}
