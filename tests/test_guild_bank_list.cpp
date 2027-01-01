// SMSG_GUILD_BANK_LIST, whose tab-name block is optional.
//
// The names come with the first tab and no other. TrinityCore and AzerothCore
// write them under `!Tab && FullUpdate` and set that flag on every tab they
// send whole; CMaNGOS sends the names as tab zero with no items, and the items
// after them with the flag clear. Nothing about a mis-parse raises - the bytes
// are all valid, they are just read a block early - so the shapes are here.
#include <catch_amalgamated.hpp>

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "core/application.hpp"
#include "game/world_packets.hpp"

namespace wowee {
namespace core {
Application* Application::instance = nullptr;
}
}

using namespace wowee::game;

namespace {

struct Writer {
    std::vector<uint8_t> bytes;
    void u8(uint8_t v) { bytes.push_back(v); }
    void u32(uint32_t v) {
        for (int i = 0; i < 4; ++i) bytes.push_back(static_cast<uint8_t>(v >> (i * 8)));
    }
    void u64(uint64_t v) {
        for (int i = 0; i < 8; ++i) bytes.push_back(static_cast<uint8_t>(v >> (i * 8)));
    }
    void cstr(const std::string& s) {
        bytes.insert(bytes.end(), s.begin(), s.end());
        bytes.push_back(0);
    }
    /// One occupied slot, in the order the reader expects it.
    void item(uint8_t slotId, uint32_t entry, uint32_t stack) {
        u8(slotId);
        u32(entry);
        u32(0);        // flags
        u32(0);        // randomPropertyId - zero, so no seed follows
        u32(stack);
        u32(0);        // permanent enchantment
        u8(0);         // charges
        u8(0);         // sockets
    }
};

/// money, tabId, remaining withdrawals, the flag, and the names if there are any.
Writer header(uint8_t tabId, bool whole, const std::vector<std::string>& tabNames = {}) {
    Writer w;
    w.u64(123456);
    w.u8(tabId);
    w.u32(7);                    // withdrawals remaining
    w.u8(whole ? 1 : 0);
    if (whole && tabId == 0) {
        w.u8(static_cast<uint8_t>(tabNames.size()));
        for (const std::string& name : tabNames) {
            w.cstr(name);
            w.cstr("INV_Misc_Bag_08");
        }
    }
    return w;
}

GuildBankList parse(Writer& w) {
    wowee::network::Packet packet(0, std::move(w.bytes));
    GuildBankList list;
    REQUIRE(GuildBankListParser::parse(packet, list));
    CHECK_FALSE(packet.hasData());
    return list;
}

GuildBankList withItems(Writer w, const std::vector<uint8_t>& slots) {
    w.u8(static_cast<uint8_t>(slots.size()));
    for (uint8_t slot : slots) w.item(slot, 1000u + slot, 1);
    return parse(w);
}

}  // namespace

TEST_CASE("the opening list carries the tabs and the first tab's items") {
    Writer w = header(0, true, {"Tab One", "Tab Two"});
    w.u8(2);
    w.item(0, 6948, 1);
    w.item(3, 4306, 20);

    const GuildBankList list = parse(w);
    CHECK(list.money == 123456u);
    CHECK(list.tabId == 0);
    CHECK(list.withdrawalsLeft == 7);
    CHECK(list.tabsIncluded);
    REQUIRE(list.tabs.size() == 2);
    CHECK(list.tabs[0].tabName == "Tab One");
    CHECK(list.tabs[1].tabName == "Tab Two");
    REQUIRE(list.items.size() == 2);
    CHECK(list.items[0].slotId == 0);
    CHECK(list.items[0].itemEntry == 6948u);
    CHECK(list.items[1].slotId == 3);
    CHECK(list.items[1].itemEntry == 4306u);
    CHECK(list.items[1].stackCount == 20u);
}

TEST_CASE("a later tab is sent whole without the names") {
    const GuildBankList list = withItems(header(2, true), {5, 6});
    CHECK(list.tabId == 2);
    CHECK(list.wholeTab);
    CHECK_FALSE(list.tabsIncluded);
    REQUIRE(list.items.size() == 2);
    CHECK(list.items[0].slotId == 5);
    CHECK(list.items[0].itemEntry == 1005u);
}

TEST_CASE("an empty slot carries nothing after its entry") {
    Writer w = header(0, true, {"Only Tab"});
    w.u8(2);
    w.u8(4);
    w.u32(0);          // empty: no flags, no stack, no enchant
    w.item(6, 858, 5);

    const GuildBankList list = parse(w);
    REQUIRE(list.items.size() == 2);
    CHECK(list.items[0].itemEntry == 0u);
    CHECK(list.items[1].slotId == 6);
    CHECK(list.items[1].itemEntry == 858u);
    CHECK(list.items[1].stackCount == 5u);
}

TEST_CASE("each tab keeps its own items") {
    GuildBankData bank;
    bank.apply(withItems(header(0, true, {"One", "Two"}), {0, 1, 2}));
    bank.apply(withItems(header(1, true), {7}));
    REQUIRE(bank.tabs.size() == 2);
    CHECK(bank.tabs[0].items.size() == 3);
    CHECK(bank.tabs[1].tabName == "Two");
    REQUIRE(bank.itemAt(1, 7));
    CHECK(bank.itemAt(1, 7)->itemEntry == 1007u);
    CHECK(bank.itemAt(0, 7) == nullptr);
    CHECK(bank.itemAt(2, 0) == nullptr);
    CHECK(bank.itemAt(-1, 0) == nullptr);

    SECTION("a tab sent whole replaces what it held") {
        bank.apply(withItems(header(1, true), {}));
        CHECK(bank.tabs[1].items.empty());
        CHECK(bank.tabs[0].items.size() == 3);
    }
    SECTION("changed slots change nothing else") {
        Writer w = header(0, false);
        w.u8(2);
        w.u8(1);
        w.u32(0);              // taken out
        w.item(2, 2589, 12);   // swapped
        bank.apply(parse(w));
        CHECK(bank.tabs[0].items.size() == 2);
        CHECK(bank.itemAt(0, 1) == nullptr);
        REQUIRE(bank.itemAt(0, 2));
        CHECK(bank.itemAt(0, 2)->itemEntry == 2589u);
    }
    SECTION("names alone leave the first tab's items") {
        bank.apply(withItems(header(0, true, {"One", "Two", "Three"}), {}));
        CHECK(bank.tabs.size() == 3);
        CHECK(bank.tabs[0].items.size() == 3);
    }
}

TEST_CASE("the rank's rights and what is left for today") {
    Writer w;
    w.u32(2);              // rank
    w.u32(0x000C0000);     // rights
    w.u32(50000);          // gold per day
    w.u8(1);               // tabs bought
    for (uint32_t tab = 0; tab < 6; ++tab) {
        w.u32(tab == 0 ? 3 : 0);
        w.u32(tab == 0 ? 0xFFFFFFFFu : 0);
    }
    wowee::network::Packet packet(0, std::move(w.bytes));
    GuildBankData bank;
    REQUIRE(GuildPermissionsParser::parse(packet, bank));
    CHECK_FALSE(packet.hasData());
    CHECK(bank.rightsKnown);
    CHECK(bank.rankId == 2u);
    CHECK(bank.rankRights == 0x000C0000u);
    CHECK(bank.tabRights[0] == 3u);
    CHECK(bank.withdrawalsLeft[0] == -1);
    CHECK(bank.tabRights[1] == 0u);
}
