// World server packet headers: the 4-byte form and the 5-byte form 3.3.5a
// servers use for packets over 0x7FFF bytes (#224)
#include <catch_amalgamated.hpp>
#include "network/world_packet_header.hpp"

#include <array>

using namespace wowee::network;

TEST_CASE("Normal header", "[world_header]") {
    const std::array<uint8_t, 4> data{0x01, 0xF9, 0xE6, 0x02};
    const auto h = decodeWorldHeader(data.data(), true);
    REQUIRE(h.headerBytes == 4);
    REQUIRE(h.size == 505);
    REQUIRE(h.opcode == 0x2E6);
}

TEST_CASE("Largest size in a normal header", "[world_header]") {
    const std::array<uint8_t, 4> data{0x7F, 0xFF, 0xF6, 0x01};
    const auto h = decodeWorldHeader(data.data(), true);
    REQUIRE(h.headerBytes == 4);
    REQUIRE(h.size == 0x7FFF);
    REQUIRE(h.opcode == 0x1F6);
}

TEST_CASE("Smallest size in a large header", "[world_header]") {
    const std::array<uint8_t, 5> data{0x80, 0x80, 0x00, 0xF6, 0x01};
    const auto h = decodeWorldHeader(data.data(), true);
    REQUIRE(h.headerBytes == 5);
    REQUIRE(h.size == 0x8000);
    REQUIRE(h.opcode == 0x1F6);
}

TEST_CASE("Large header that starts 81 7D, as in #224", "[world_header]") {
    const std::array<uint8_t, 5> data{0x81, 0x7D, 0x12, 0xF6, 0x01};
    const auto h = decodeWorldHeader(data.data(), true);
    REQUIRE(h.headerBytes == 5);
    REQUIRE(h.size == 0x17D12);
    REQUIRE(h.opcode == 0x1F6);
}

TEST_CASE("Classic and TBC have no large header", "[world_header]") {
    const std::array<uint8_t, 4> data{0x81, 0x7D, 0xF6, 0x01};
    const auto h = decodeWorldHeader(data.data(), false);
    REQUIRE(h.headerBytes == 4);
    REQUIRE(h.size == 0x817D);
    REQUIRE(h.opcode == 0x1F6);
}
