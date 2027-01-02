// Friends who are online but away or busy. FriendStatus is a bitmask, and
// SocialMgr writes 0x02 for away and 0x04 for busy without 0x01 beside them.
// See game_replay.hpp.
#include <catch_amalgamated.hpp>

#include "addons/lua_engine.hpp"
#include "game_replay.hpp"

#include <string>

using replay::Session;
using wowee::game::Opcode;
using wowee::game::wireOpcode;
using wowee::network::Packet;

namespace {

constexpr uint64_t kFriend = 0x201;

// SocialMgr's contact list with one friend in it. Offline carries no details.
Packet contactList(uint8_t status) {
    Packet p(wireOpcode(Opcode::SMSG_CONTACT_LIST));
    p.writeUInt32(1);  // mask: friends
    p.writeUInt32(1);  // count
    p.writeUInt64(kFriend);
    p.writeUInt32(1);  // flags: friend
    p.writeString("");
    p.writeUInt8(status);
    if (status != 0) {
        p.writeUInt32(12);  // area
        p.writeUInt32(35);  // level
        p.writeUInt32(8);   // class
    }
    return p;
}

const wowee::game::ContactEntry* contact(Session& s) {
    for (const auto& c : s.handler().getContacts())
        if (c.guid == kFriend) return &c;
    return nullptr;
}

}  // namespace

TEST_CASE("an away or busy friend is online", "[replay][friends]") {
    // online, away, busy, and online as a recruited friend
    const uint8_t status = GENERATE(uint8_t{0x01}, uint8_t{0x02}, uint8_t{0x04}, uint8_t{0x09});
    CAPTURE(static_cast<int>(status));
    Session s;
    s.receive(contactList(status));
    REQUIRE(contact(s) != nullptr);
    CHECK(contact(s)->isOnline());
}

TEST_CASE("a friend without a status is offline", "[replay][friends]") {
    Session s;
    s.receive(contactList(0x00));
    REQUIRE(contact(s) != nullptr);
    CHECK_FALSE(contact(s)->isOnline());
}

// The friends list draws the away and busy icons when GetFriendInfo's sixth
// answer equals these globals.
TEST_CASE("an away or busy friend carries the interface's own flag", "[replay][friends]") {
    Session s;
    wowee::addons::LuaEngine lua;
    REQUIRE(lua.initialize());
    lua.setGameHandler(&s.handler());
    REQUIRE(lua.executeString("CHAT_FLAG_AFK = '<Away>' CHAT_FLAG_DND = '<Busy>'"));
    const auto flagIs = [&](const std::string& wanted) {
        return lua.executeString("assert(select(6, GetFriendInfo(1)) == " + wanted + ")");
    };
    s.receive(contactList(0x02));
    CHECK(flagIs("CHAT_FLAG_AFK"));
    s.receive(contactList(0x04));
    CHECK(flagIs("CHAT_FLAG_DND"));
    s.receive(contactList(0x01));
    CHECK(flagIs("''"));
}
