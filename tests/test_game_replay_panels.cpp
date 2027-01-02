// What the interface's panels are told: the battleground list, the channel
// list, currencies and honorable kills. See game_replay.hpp.
#include <catch_amalgamated.hpp>

#include "game_replay.hpp"

#include <algorithm>

using replay::Session;
using wowee::game::Opcode;
using wowee::game::UF;
using wowee::network::Packet;

namespace {

Packet channelJoined(const std::string& name) {
    Packet p(wowee::game::wireOpcode(Opcode::SMSG_CHANNEL_NOTIFY));
    p.writeUInt8(static_cast<uint8_t>(wowee::game::ChannelNotifyType::YOU_JOINED));
    p.writeString(name);
    p.writeUInt8(0);
    p.writeUInt32(0);
    p.writeUInt32(0);
    return p;
}

// Channel::List
Packet channelList(const std::string& name, uint64_t member) {
    Packet p(wowee::game::wireOpcode(Opcode::SMSG_CHANNEL_LIST));
    p.writeUInt8(1);
    p.writeString(name);
    p.writeUInt8(0);
    p.writeUInt32(1);
    p.writeUInt64(member);
    p.writeUInt8(0);
    return p;
}

// WorldPackets::Query::QueryPlayerNameResponse, 3.3.5
Packet playerName(uint64_t guid, const std::string& name) {
    Packet p(wowee::game::wireOpcode(Opcode::SMSG_NAME_QUERY_RESPONSE));
    p.writePackedGuid(guid);
    p.writeUInt8(0);
    p.writeString(name);
    p.writeString("");
    p.writeUInt8(1);  // race
    p.writeUInt8(0);  // gender
    p.writeUInt8(1);  // class
    p.writeUInt8(0);  // no declined names
    return p;
}

std::vector<std::string> rowNames(const wowee::game::GameHandler& gh) {
    std::vector<std::string> names;
    for (const auto& row : gh.getChannelRows()) names.push_back(row.name);
    return names;
}

}  // namespace

// WorldPackets::Battleground::BattlefieldList::Write
TEST_CASE("the random battleground's rewards are read from its list", "[replay][panels]") {
    Session s;
    Packet p(wowee::game::wireOpcode(Opcode::SMSG_BATTLEFIELD_LIST));
    p.writeUInt64(0);
    p.writeUInt8(1);     // pvpAnywhere
    p.writeUInt32(32);
    p.writeUInt8(0);
    p.writeUInt8(0);
    p.writeUInt8(1);     // holiday: won today
    p.writeUInt32(1860);
    p.writeUInt32(25);
    p.writeUInt32(310);
    p.writeUInt8(1);     // the random one
    p.writeUInt8(0);
    p.writeUInt32(1861);
    p.writeUInt32(26);
    p.writeUInt32(311);
    p.writeUInt32(2);
    p.writeUInt32(7);
    p.writeUInt32(9);
    s.receive(p);

    const auto& list = s.handler().getAvailableBgs();
    REQUIRE(list.size() == 1);
    CHECK(list[0].bgTypeId == 32);
    CHECK(list[0].holiday.wonToday);
    CHECK(list[0].holiday.winHonor == 1860);
    REQUIRE(list[0].random.has_value());
    CHECK_FALSE(list[0].random->wonToday);
    CHECK(list[0].random->winHonor == 1861);
    CHECK(list[0].random->winArena == 26);
    CHECK(list[0].random->lossHonor == 311);
    CHECK(list[0].instanceIds == std::vector<uint32_t>{7, 9});
}

// BattleGroundQueue::BuildBattleGroundListPacket in cmangos. Classic names the
// battleground by its map.
TEST_CASE("the older battleground lists open with the battlemaster", "[replay][panels]") {
    for (const auto& [expansion, wireId] :
         {std::pair{"classic", 489u}, {"turtle", 489u}, {"tbc", 2u}}) {
        CAPTURE(expansion);
        Session s(expansion);
        Packet p(wowee::game::wireOpcode(Opcode::SMSG_BATTLEFIELD_LIST));
        p.writeUInt64(0xF130000000001234ull);
        p.writeUInt32(wireId);
        p.writeUInt8(0);
        p.writeUInt32(1);
        p.writeUInt32(5);
        s.receive(p);
        const auto& list = s.handler().getAvailableBgs();
        REQUIRE(list.size() == 1);
        CHECK(list[0].bgTypeId == 2);
        CHECK(list[0].instanceIds == std::vector<uint32_t>{5});
    }
}

TEST_CASE("joined channels are listed under World and Custom", "[replay][panels]") {
    Session s;
    s.receive(channelJoined("mine"));
    s.receive(channelJoined("General - Stormwind City"));
    auto& gh = s.handler();
    CHECK(rowNames(gh) == std::vector<std::string>{"Group", "World", "General - Stormwind City",
                                                   "Custom", "mine"});
    const auto rows = gh.getChannelRows();
    CHECK(rows[0].isHeader);
    CHECK(rows[0].count == 0);
    CHECK(rows[2].number == 2);
    CHECK(rows[4].number == 1);
    CHECK(gh.getChannelRowIndex("mine") == 5);

    gh.setChannelCategoryCollapsed("CHANNEL_CATEGORY_WORLD", true);
    CHECK(rowNames(gh) == std::vector<std::string>{"Group", "World", "Custom", "mine"});
    CHECK(gh.getChannelRowIndex("mine") == 4);
    CHECK(gh.getChannelRowIndex("General - Stormwind City") == 0);
}

TEST_CASE("a channel member is named when the name arrives", "[replay][panels]") {
    Session s;
    constexpr uint64_t kOther = 0x77;
    s.receive(channelJoined("mine"));
    s.receive(channelList("mine", kOther));
    REQUIRE(s.handler().getChannelRoster("mine").size() == 1);
    CHECK(s.handler().getChannelRoster("mine")[0].name.empty());
    CHECK(s.sent().of(Opcode::CMSG_NAME_QUERY).size() == 1);

    s.receive(playerName(kOther, "Otherone"));
    CHECK(s.handler().getChannelRoster("mine")[0].name == "Otherone");
}

TEST_CASE("honorable kills are read from the player's fields", "[replay][panels]") {
    Session s;
    s.spawnPlayer({{UF::PLAYER_FIELD_KILLS, 3u | (5u << 16)},
                   {UF::PLAYER_FIELD_TODAY_CONTRIBUTION, 30},
                   {UF::PLAYER_FIELD_YESTERDAY_CONTRIBUTION, 50},
                   {UF::PLAYER_FIELD_LIFETIME_HONORABLE_KILLS, 77}});
    const auto& gh = s.handler();
    CHECK(gh.getPvpToday().kills == 3);
    CHECK(gh.getPvpToday().honor == 30);
    CHECK(gh.getPvpYesterday().kills == 5);
    CHECK(gh.getPvpYesterday().honor == 50);
    CHECK(gh.getLifetimeHonorableKills() == 77);
}

// The slots badges and emblems are kept in, which count as carried.
TEST_CASE("an item in a currency slot is counted", "[replay][panels]") {
    Session s;
    constexpr uint32_t kEmblemOfFrost = 49426;
    constexpr uint64_t kStack = 0x99;  // the low half is all the field below carries
    s.receive(replay::UpdateObject().create(
        kStack, wowee::game::ObjectType::ITEM,
        {{UF::OBJECT_FIELD_ENTRY, kEmblemOfFrost}, {UF::ITEM_FIELD_STACK_COUNT, 23}}));
    replay::UpdateObject::Fields fields{{UF::PLAYER_FIELD_COINAGE, 1}};
    fields[UF::PLAYER_FIELD_CURRENCYTOKEN_SLOT_1] = static_cast<uint32_t>(kStack);
    s.spawnPlayer(fields);
    CHECK(s.handler().getInventory().getCurrencySlot(0).item.itemId == kEmblemOfFrost);
}

// The three stand in a row in every version's UpdateFields: the explored zones,
// rested experience, then money.
TEST_CASE("explored zones, rested experience and money are adjacent", "[replay][panels]") {
    for (const auto& [expansion, zones] :
         {std::pair{"classic", 64}, {"turtle", 64}, {"tbc", 128}, {"wotlk", 128}}) {
        CAPTURE(expansion);
        Session s(expansion);
        const int first = wowee::game::fieldIndex(UF::PLAYER_EXPLORED_ZONES_START);
        CHECK(wowee::game::fieldIndex(UF::PLAYER_REST_STATE_EXPERIENCE) == first + zones);
        CHECK(wowee::game::fieldIndex(UF::PLAYER_FIELD_COINAGE) == first + zones + 1);
    }
}
