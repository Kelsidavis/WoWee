// The guild bank against a server: what it is asked, and what the interface's
// functions answer from what it said. See game_replay.hpp.
#include <catch_amalgamated.hpp>

#include "game_replay.hpp"

#include "addons/lua_engine.hpp"

#include <initializer_list>
#include <string>
#include <utility>
#include <vector>

using replay::Session;
using wowee::game::Opcode;
using wowee::network::Packet;

namespace {

constexpr uint64_t kVault = 0xF110000000000777ull;
constexpr uint64_t kMember = 0x0000000000000099ull;

// A client in a guild, standing at the vault, with the interface's functions.
struct Vault {
    explicit Vault(const char* expansion = "wotlk") : s(expansion) {
        wowee::game::Character ch{};
        ch.guid = Session::kPlayerGuid;
        ch.guildId = 7;
        s.handler().charactersRef().push_back(ch);
        s.handler().setActiveCharacterGuid(Session::kPlayerGuid);
        s.handler().setAddonEventCallback(
            [this](const std::string& name, const std::vector<std::string>&) {
                events.push_back(name);
            });
        REQUIRE(lua.initialize());
        lua.setGameHandler(&s.handler());
        s.handler().openGuildBank(kVault);
    }

    void run(const std::string& code) {
        const bool ok = lua.executeString(code);
        INFO(lua.lastError());
        REQUIRE(ok);
    }
    std::size_t fired(const std::string& name) const {
        return static_cast<std::size_t>(std::count(events.begin(), events.end(), name));
    }

    // As TrinityCore and AzerothCore write it.
    void list(uint8_t tab, bool whole, const std::vector<std::pair<uint8_t, uint32_t>>& items) {
        Packet p(wowee::game::wireOpcode(Opcode::SMSG_GUILD_BANK_LIST));
        p.writeUInt64(1000);
        p.writeUInt8(tab);
        p.writeUInt32(1);
        p.writeUInt8(whole ? 1 : 0);
        if (whole && tab == 0) {
            p.writeUInt8(2);
            for (const char* name : {"Herbs", "Gems"}) {
                p.writeString(name);
                p.writeString("INV_Misc_Herb_08");
            }
        }
        p.writeUInt8(static_cast<uint8_t>(items.size()));
        for (const auto& [slot, entry] : items) {
            p.writeUInt8(slot);
            p.writeUInt32(entry);
            if (entry == 0) continue;
            p.writeUInt32(0);
            p.writeUInt32(0);
            p.writeUInt32(1);
            p.writeUInt32(0);
            p.writeUInt8(0);
            p.writeUInt8(0);
        }
        s.receive(p);
    }

    std::vector<std::string> events;
    Session s;
    wowee::addons::LuaEngine lua;
};

// The bytes after the vault's guid in the one swap sent.
std::vector<uint8_t> swapSent(const Session& s) {
    const auto sent = s.sent().of(Opcode::CMSG_GUILD_BANK_SWAP_ITEMS);
    REQUIRE(sent.size() == 1);
    const auto& body = sent.front().getData();
    return {body.begin() + 8, body.end()};
}

}  // namespace

TEST_CASE("opening the guild bank asks for its tabs and the rank's rights", "[replay][guildbank]") {
    Vault v;
    CHECK(v.s.sent().of(Opcode::CMSG_GUILD_BANKER_ACTIVATE).size() == 1);
    CHECK(v.s.sent().of(Opcode::MSG_GUILD_PERMISSIONS).size() == 1);
    CHECK(v.s.sent().of(Opcode::MSG_GUILD_BANK_MONEY_WITHDRAWN).size() == 1);
}

TEST_CASE("the guild bank shows each tab and keeps the one chosen", "[replay][guildbank]") {
    Vault v;
    v.list(0, true, {{0, 765}, {1, 785}});
    v.run("local name, icon = GetGuildBankTabInfo(1) "
          "assert(name == 'Herbs') assert(icon == 'Interface\\\\Icons\\\\inv_misc_herb_08')");
    v.run("SetCurrentGuildBankTab(2)");
    v.list(1, true, {{4, 818}});
    v.run("assert(GetNumGuildBankTabs() == 2) assert(GetGuildBankItemInfo(2, 5)) "
          "assert(GetGuildBankItemInfo(1, 1))");

    // Another member takes something from the first tab.
    v.list(0, false, {{0, 0}});
    v.run("assert(GetCurrentGuildBankTab() == 2) assert(not GetGuildBankItemInfo(1, 1)) "
          "assert(GetGuildBankItemInfo(1, 2)) assert(GetGuildBankItemInfo(2, 5))");
}

TEST_CASE("the guild bank's rights and allowances are the server's", "[replay][guildbank]") {
    Vault v;
    v.list(0, true, {});
    Packet rights(wowee::game::wireOpcode(Opcode::MSG_GUILD_PERMISSIONS));
    rights.writeUInt32(3);
    rights.writeUInt32(0x00080000);
    rights.writeUInt32(100000);
    rights.writeUInt8(2);
    for (int tab = 0; tab < 6; ++tab) {
        rights.writeUInt32(tab == 0 ? 3 : 0);
        rights.writeUInt32(tab == 0 ? 5 : 0);
    }
    v.s.receive(rights);
    Packet left(wowee::game::wireOpcode(Opcode::MSG_GUILD_BANK_MONEY_WITHDRAWN));
    left.writeUInt32(2500);
    v.s.receive(left);
    v.run("local _, _, view, put, perDay, today = GetGuildBankTabInfo(1) "
          "assert(view and put and perDay == 5 and today == 5) "
          "_, _, view, put = GetGuildBankTabInfo(2) assert(not view and not put) "
          "assert(GetGuildBankWithdrawMoney() == 2500) assert(CanWithdrawGuildBankMoney())");
}

TEST_CASE("taking an item out of the guild bank", "[replay][guildbank]") {
    Vault v;
    v.list(0, true, {{5, 765}});
    SECTION("a right-click leaves the slot to the server") {
        v.run("AutoStoreGuildBankItem(1, 6)");
        CHECK(swapSent(v.s) == std::vector<uint8_t>{0, 0, 5, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0});
    }
    SECTION("part of a stack onto a backpack square") {
        v.run("SplitGuildBankItem(1, 6, 3) PickupContainerItem(0, 1)");
        CHECK(swapSent(v.s) == std::vector<uint8_t>{0, 0, 5, 0, 0, 0, 0, 0, 0xFF, 23, 1, 3, 0, 0, 0});
    }
    SECTION("to another square of the bank") {
        v.run("PickupGuildBankItem(1, 6) PickupGuildBankItem(2, 9)");
        CHECK(swapSent(v.s) ==
              std::vector<uint8_t>{1, 1, 8, 0, 0, 0, 0, 0, 5, 0, 0, 0, 0, 0, 0, 0, 0, 0});
    }
    SECTION("back where it was") {
        v.run("PickupGuildBankItem(1, 6) PickupGuildBankItem(1, 6)");
        CHECK(v.s.sent().of(Opcode::CMSG_GUILD_BANK_SWAP_ITEMS).empty());
    }
}

TEST_CASE("2.4.3 counts a guild bank stack in one byte", "[replay][guildbank]") {
    Vault v("tbc");
    v.list(0, true, {{5, 765}});
    SECTION("any bag slot") {
        v.run("AutoStoreGuildBankItem(1, 6)");
        CHECK(swapSent(v.s) == std::vector<uint8_t>{0, 0, 5, 0, 0, 0, 0, 1, 0, 1, 0});
    }
    SECTION("within the bank") {
        v.run("SplitGuildBankItem(1, 6, 3) PickupGuildBankItem(2, 9)");
        CHECK(swapSent(v.s) == std::vector<uint8_t>{1, 1, 8, 0, 0, 0, 0, 0, 5, 0, 0, 0, 0, 0, 3});
    }
}

TEST_CASE("the guild bank log waits for its names", "[replay][guildbank]") {
    Vault v;
    v.list(0, true, {});
    Packet log(wowee::game::wireOpcode(Opcode::MSG_GUILD_BANK_LOG_QUERY));
    log.writeUInt8(0);
    log.writeUInt8(1);
    log.writeUInt8(1);
    log.writeUInt64(kMember);
    log.writeUInt32(765);
    log.writeUInt32(2);
    log.writeUInt32(7200);
    v.s.receive(log);
    CHECK(v.s.sent().of(Opcode::CMSG_NAME_QUERY).size() == 1);
    v.run("local kind, name, link = GetGuildBankTransaction(1, 1) "
          "assert(kind == 'deposit') assert(name == nil) assert(link:find('Item #765', 1, true))");

    const std::size_t before = v.fired("GUILDBANKLOG_UPDATE");
    Packet name(wowee::game::wireOpcode(Opcode::SMSG_NAME_QUERY_RESPONSE));
    name.writePackedGuid(kMember);
    name.writeUInt8(0);
    name.writeString("Tompa");
    name.writeString("");
    name.writeUInt8(1);
    name.writeUInt8(0);
    name.writeUInt8(1);
    name.writeUInt8(0);
    v.s.receive(name);
    v.s.handler().update(0.016f);
    CHECK(v.fired("GUILDBANKLOG_UPDATE") == before + 1);
    v.run("local _, name = GetGuildBankTransaction(1, 1) assert(name == 'Tompa')");
}
