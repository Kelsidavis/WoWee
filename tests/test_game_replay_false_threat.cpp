// UnitThreatSituation, asked from Lua. This client works threat out from who a
// unit is looking at, which only means a fight for a creature in combat: a
// healer targets the player too. See game_replay.hpp.
#include <catch_amalgamated.hpp>

#include "addons/lua_engine.hpp"
#include "game_replay.hpp"

#include <string>
#include <utility>

using replay::Session;
using replay::UpdateObject;
using wowee::game::ObjectType;
using wowee::game::Opcode;
using wowee::game::UF;
using wowee::game::wireOpcode;
using wowee::network::Packet;

namespace {

// An assertion inside Lua. LuaEngine::evaluateBoolean doesn't return the
// expression's own value here, so it can't be used to check one.
bool isTrue(wowee::addons::LuaEngine& lua, const std::string& expression) {
    return lua.executeString("assert(" + expression + ")");
}

constexpr uint64_t kWolf = 0xF130000001000001ull;

constexpr uint64_t kAlder = 0x101, kBirch = 0x102;

// Group::SendUpdateToPlayer, which leaves out the player it is sent to.
Packet roster(uint8_t groupType = 0) {
    Packet p(wireOpcode(Opcode::SMSG_GROUP_LIST));
    p.writeUInt8(groupType);
    p.writeUInt8(0);                       // the player's subgroup
    p.writeUInt8(0);                       // the player's flags
    p.writeUInt8(0);                       // roles
    p.writeUInt64(0x1F50000000000001ull);  // the group's own guid
    p.writeUInt32(1);                      // update counter
    p.writeUInt32(2);
    for (const auto& [name, guid] : {std::pair{"Alder", kAlder}, std::pair{"Birch", kBirch}}) {
        p.writeString(name);
        p.writeUInt64(guid);
        p.writeUInt8(1);                   // online
        p.writeUInt8(0);                   // subgroup
        p.writeUInt8(0);                   // flags
        p.writeUInt8(0);                   // roles
    }
    p.writeUInt64(kAlder);                 // leader
    p.writeUInt8(3);                       // group loot
    p.writeUInt64(0);                      // master looter
    p.writeUInt8(2);                       // threshold
    p.writeUInt8(0);                       // dungeon difficulty
    p.writeUInt8(0);                       // raid difficulty
    p.writeUInt8(0);
    return p;
}

}  // namespace

TEST_CASE("a friend targeting the player is not fighting them", "[replay][falsethreat]") {
    Session s;
    wowee::addons::LuaEngine lua;
    REQUIRE(lua.initialize());
    lua.setGameHandler(&s.handler());
    s.spawnPlayer({{UF::UNIT_FIELD_HEALTH, 100}});
    s.receive(roster());
    const auto me = static_cast<uint32_t>(Session::kPlayerGuid);
    s.receive(UpdateObject().create(kAlder, ObjectType::PLAYER,
                                    {{UF::UNIT_FIELD_HEALTH, 100}, {UF::UNIT_FIELD_TARGET_LO, me}}));
    CHECK(isTrue(lua, "UnitThreatSituation('player', 'party1') ~= 3"));

    constexpr uint32_t kInCombat = 0x00080000;  // UNIT_FLAG_IN_COMBAT
    s.receive(UpdateObject().create(kWolf, ObjectType::UNIT,
                                    {{UF::UNIT_FIELD_HEALTH, 100},
                                     {UF::UNIT_FIELD_FLAGS, kInCombat},
                                     {UF::UNIT_FIELD_TARGET_LO, me}}));
    s.handler().setTarget(kWolf);
    CHECK(isTrue(lua, "UnitThreatSituation('player', 'target') == 3"));
}
