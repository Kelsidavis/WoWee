// A group loot roll for an item this client has not seen before, through
// GameHandler's own dispatch. SMSG_LOOT_START_ROLL names the item by number
// only, so the name arrives in a later packet, after the roll window is up and
// the roll has been announced in chat. Built as AzerothCore's
// Group::SendLootStartRoll, SendLootRollWon, SendLootAllPassed and
// WorldSession::HandleItemQuerySingleOpcode write them. See game_replay.hpp.
#include <catch_amalgamated.hpp>

#include "game_replay.hpp"

#include <string>
#include <vector>

using replay::Session;
using wowee::game::Opcode;
using wowee::game::wireOpcode;
using wowee::network::Packet;

namespace {

constexpr uint64_t kCorpse = 0xF130000299000017ull;
constexpr uint32_t kSlot = 2;
constexpr uint32_t kItem = 3066;  // Bright Gloves

Packet startRoll() {
    Packet p(wireOpcode(Opcode::SMSG_LOOT_START_ROLL));
    p.writeUInt64(kCorpse);
    p.writeUInt32(34);     // map
    p.writeUInt32(kSlot);
    p.writeUInt32(kItem);
    p.writeUInt32(0);      // random suffix
    p.writeUInt32(0);      // random property
    p.writeUInt32(1);      // items in stack
    p.writeUInt32(60000);  // countdown
    p.writeUInt8(0x07);    // need, greed, disenchant
    return p;
}

Packet rollWon() {
    Packet p(wireOpcode(Opcode::SMSG_LOOT_ROLL_WON));
    p.writeUInt64(kCorpse);
    p.writeUInt32(kSlot);
    p.writeUInt32(kItem);
    p.writeUInt32(0);      // random suffix
    p.writeUInt32(0);      // random property
    p.writeUInt64(Session::kPlayerGuid);
    p.writeUInt8(87);      // number rolled
    p.writeUInt8(2);       // greed
    return p;
}

Packet allPassed() {
    Packet p(wireOpcode(Opcode::SMSG_LOOT_ALL_PASSED));
    p.writeUInt64(kCorpse);
    p.writeUInt32(kSlot);
    p.writeUInt32(kItem);
    p.writeUInt32(0);      // random property
    p.writeUInt32(0);      // random suffix
    return p;
}

Packet itemAnswer() {
    Packet p(wireOpcode(Opcode::SMSG_ITEM_QUERY_SINGLE_RESPONSE));
    p.writeUInt32(kItem);
    p.writeUInt32(4);           // class: armour
    p.writeUInt32(1);           // subclass: cloth
    p.writeUInt32(0xFFFFFFFF);  // sound override
    p.writeString("Bright Gloves");
    for (int i = 0; i < 3; ++i) p.writeUInt8(0);  // names two to four
    p.writeUInt32(16891);       // display
    p.writeUInt32(2);           // quality: uncommon
    p.writeUInt32(0);           // flags
    p.writeUInt32(0);           // flags 2
    p.writeUInt32(2485);        // buy price
    p.writeUInt32(497);         // sell price
    p.writeUInt32(10);          // inventory type: hands
    p.writeUInt32(0xFFFFFFFF);  // classes
    p.writeUInt32(0xFFFFFFFF);  // races
    p.writeUInt32(24);          // item level
    p.writeUInt32(19);          // required level
    // Skill to container slots, stats, damage, resistances, spells and the
    // rest: nothing here reads them, so they are all zero.
    for (int i = 0; i < 120; ++i) p.writeUInt32(0);
    return p;
}

Packet itemUnknown() {
    Packet p(wireOpcode(Opcode::SMSG_ITEM_QUERY_SINGLE_RESPONSE));
    p.writeUInt32(kItem | 0x80000000u);
    return p;
}

std::vector<std::string> chat(Session& s) {
    std::vector<std::string> lines;
    for (const auto& m : s.handler().getChatHistory()) lines.push_back(m.message);
    return lines;
}

}  // namespace

TEST_CASE("a roll window redrawn when its item arrives reads the name", "[replay][lootroll]") {
    Session s;
    int rollId = 0;
    // What GetLootRollItemInfo would answer the window with, at the moment the
    // interface is told the item is known and fills the window in again.
    std::string nameAtRedraw;
    int qualityAtRedraw = -1;
    s.handler().setAddonEventCallback(
        [&](const std::string& event, const std::vector<std::string>& args) {
            if (event == "START_LOOT_ROLL") rollId = std::stoi(args.at(0));
            if (event == "GET_ITEM_INFO_RECEIVED") {
                const auto* roll = s.handler().getLootRoll(rollId);
                REQUIRE(roll);
                nameAtRedraw = roll->itemName;
                qualityAtRedraw = roll->itemQuality;
            }
        });

    s.receive(startRoll());
    REQUIRE(rollId != 0);
    REQUIRE(s.sent().of(Opcode::CMSG_ITEM_QUERY_SINGLE).size() == 1);

    s.receive(itemAnswer());
    CHECK(nameAtRedraw == "Bright Gloves");
    CHECK(qualityAtRedraw == 2);
}

TEST_CASE("chat names a rolled item once its name is known", "[replay][lootroll]") {
    Session s;
    SECTION("a roll starting, and won before the name arrives") {
        s.receive(startRoll());
        s.receive(rollWon());
        for (const auto& line : chat(s)) CHECK(line.find("Item #") == std::string::npos);
        s.receive(itemAnswer());
        const auto lines = chat(s);
        REQUIRE(lines.size() == 2);
        CHECK(lines[0].find("Loot roll started for ") == 0);
        CHECK(lines[0].find("[Bright Gloves]") != std::string::npos);
        CHECK(lines[1].find(" won ") != std::string::npos);
        CHECK(lines[1].find("[Bright Gloves]") != std::string::npos);
        CHECK(lines[1].find(" (Greed - 87)") != std::string::npos);
    }
    SECTION("everybody passing before the name arrives") {
        s.receive(allPassed());
        s.receive(itemAnswer());
        const auto lines = chat(s);
        REQUIRE(lines.size() == 1);
        CHECK(lines[0].find("Everyone passed on ") == 0);
        CHECK(lines[0].find("[Bright Gloves]") != std::string::npos);
    }
    SECTION("an item already known is named straight away") {
        s.handler().ensureItemInfo(kItem);
        s.receive(itemAnswer());
        s.receive(startRoll());
        const auto lines = chat(s);
        REQUIRE(lines.size() == 1);
        CHECK(lines[0].find("[Bright Gloves]") != std::string::npos);
    }
    SECTION("an item the server does not know keeps its number, and is asked about once") {
        s.receive(startRoll());
        s.receive(itemUnknown());
        const auto lines = chat(s);
        REQUIRE(lines.size() == 1);
        CHECK(lines[0].find("[Item #3066]") != std::string::npos);
        CHECK(s.sent().of(Opcode::CMSG_ITEM_QUERY_SINGLE).size() == 1);
    }
}
