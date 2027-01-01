// Moving between maps: what the server says before it, and what the client
// answers with. See game_replay.hpp.
#include <catch_amalgamated.hpp>

#include "game_replay.hpp"

using replay::Session;
using wowee::game::Opcode;
using wowee::network::Packet;

namespace {

constexpr uint64_t kShip = 0x1FC0000000000014ull;

Packet transferPending(uint32_t mapId, bool aboard) {
    Packet p(wowee::game::wireOpcode(Opcode::SMSG_TRANSFER_PENDING));
    p.writeUInt32(mapId);
    if (aboard) {
        p.writeUInt32(176310);  // transport entry
        p.writeUInt32(0);       // the map it leaves
    }
    return p;
}

Packet newWorld(uint32_t mapId, float x, float y, float z) {
    Packet p(wowee::game::wireOpcode(Opcode::SMSG_NEW_WORLD));
    p.writeUInt32(mapId);
    for (float v : {x, y, z, 0.0f}) p.writeFloat(v);
    return p;
}

Packet controlUpdate(uint64_t guid, bool allow) {
    Packet p(wowee::game::wireOpcode(Opcode::SMSG_CLIENT_CONTROL_UPDATE));
    p.writePackedGuid(guid);
    p.writeUInt8(allow ? 1 : 0);
    return p;
}

// WotLK only, whose layout the harness writes create blocks in.
void boardShip(Session& s) {
    s.receive(replay::UpdateObject().createTransport(kShip));
    s.handler().setPlayerOnTransport(kShip, {1.0f, 2.0f, 3.0f});
    REQUIRE(s.handler().isOnTransport());
}

std::size_t moverClaims(const Session& s) {
    return s.sent().of(Opcode::CMSG_SET_ACTIVE_MOVER).size();
}

}  // namespace

TEST_CASE("a player teleported off a ship does not wait for it", "[replay][transfer]") {
    Session s;
    boardShip(s);
    s.receive(transferPending(1, false));
    s.receive(newWorld(1, 1600.0f, -4400.0f, 10.0f));
    CHECK_FALSE(s.handler().hasPendingPlayerTransportWorldTransfer());
    CHECK_FALSE(s.handler().isOnTransport());
    CHECK(s.sent().of(Opcode::MSG_MOVE_WORLDPORT_ACK).size() == 1);
}

TEST_CASE("a player crossing aboard a ship waits for it", "[replay][transfer]") {
    Session s;
    boardShip(s);
    s.receive(transferPending(1, true));
    s.receive(newWorld(1, 1.0f, 2.0f, 3.0f));
    CHECK(s.handler().hasPendingPlayerTransportWorldTransfer());

    // And a teleport away before it turns up ends the wait.
    s.receive(transferPending(530, false));
    s.receive(newWorld(530, -1800.0f, 5300.0f, -12.0f));
    CHECK_FALSE(s.handler().hasPendingPlayerTransportWorldTransfer());
}

TEST_CASE("the client names its mover when it is given control", "[replay][transfer]") {
    for (const char* expansion : {"classic", "turtle", "tbc", "wotlk"}) {
        CAPTURE(expansion);
        Session s(expansion);
        s.receive(controlUpdate(Session::kPlayerGuid, false));
        CHECK(moverClaims(s) == 0);
        s.receive(controlUpdate(Session::kPlayerGuid, true));
        CHECK(moverClaims(s) == 1);
        // Somebody else's.
        s.receive(controlUpdate(0x77, true));
        CHECK(moverClaims(s) == 1);
        s.receive(newWorld(1, 1600.0f, -4400.0f, 10.0f));
        CHECK(moverClaims(s) == 2);
    }
}

TEST_CASE("account-bound and unique-equipped are read from their own flags", "[replay][item]") {
    wowee::game::ItemQueryResponseData item;
    Session wotlk("wotlk");
    item.itemFlags = 0x08000000;
    CHECK(item.isAccountBound());
    CHECK_FALSE(item.isUniqueEquipped());
    item.itemFlags = 0x00080000;
    CHECK(item.isUniqueEquipped());
    CHECK_FALSE(item.isAccountBound());
    // A quest glow, which used to be read as unique-equipped.
    item.itemFlags = 0x01000000;
    CHECK_FALSE(item.isUniqueEquipped());
}
