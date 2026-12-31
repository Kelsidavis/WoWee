// SMSG_INITIAL_SPELLS for a character that knows thousands of spells.
//
// The parser stopped at 1024, and the spells it left unread were then taken for
// the cooldown count and the cooldowns: a character with 3558 spells had 2534
// of them missing and hundreds of cooldowns that were spell ids.
#include <catch_amalgamated.hpp>

#include <cstdint>
#include <vector>

#include "core/application.hpp"
#include "game/world_packets.hpp"
#include "network/packet.hpp"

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
    void u16(uint16_t v) { u8(static_cast<uint8_t>(v)); u8(static_cast<uint8_t>(v >> 8)); }
    void u32(uint32_t v) { u16(static_cast<uint16_t>(v)); u16(static_cast<uint16_t>(v >> 16)); }
};

std::vector<uint8_t> build(uint16_t spells, bool vanilla) {
    Writer w;
    w.u8(0);
    w.u16(spells);
    for (uint32_t i = 1; i <= spells; ++i) {
        if (vanilla) w.u16(static_cast<uint16_t>(i)); else w.u32(i);
        w.u16(0);
    }
    w.u16(1);  // one cooldown
    if (vanilla) w.u16(8690); else w.u32(8690);
    w.u16(6948);
    w.u16(0);
    w.u32(60000);
    w.u32(0);
    return w.bytes;
}

}  // namespace

TEST_CASE("thousands of spells are read, and the cooldowns after them", "[spells][wire]") {
    for (const bool vanilla : {false, true}) {
        INFO("vanilla format " << vanilla);
        wowee::network::Packet packet(0x012A, build(3558, vanilla));
        InitialSpellsData data;
        REQUIRE(InitialSpellsParser::parse(packet, data, vanilla));
        REQUIRE(data.spellIds.size() == 3558);
        CHECK(data.spellIds.back() == 3558);
        REQUIRE(data.cooldowns.size() == 1);
        CHECK(data.cooldowns[0].spellId == 8690);
        CHECK(data.cooldowns[0].itemId == 6948);
        CHECK(data.cooldowns[0].cooldownMs == 60000);
    }
}

TEST_CASE("a spell count the packet does not carry stops at what is there", "[spells][wire]") {
    auto bytes = build(3, false);
    bytes[1] = bytes[2] = 0xFF;
    wowee::network::Packet packet(0x012A, bytes);
    InitialSpellsData data;
    REQUIRE(InitialSpellsParser::parse(packet, data));
    CHECK(data.spellIds.size() <= bytes.size() / 6);
}
