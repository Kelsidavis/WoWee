#include "catch_amalgamated.hpp"
#include "game/world_packets.hpp"
#include "game/player_name_forms.hpp"
#include "network/packet.hpp"
#include "core/application.hpp"

namespace wowee::core {
Application* Application::instance = nullptr;
}

using namespace wowee;
TEST_CASE("12340 name response accepts only complete five-case tails") {
    network::Packet packet(0x51);
    packet.writePackedGuid(3);
    packet.writeUInt8(0);
    packet.writeString("Зунар");
    packet.writeString("");
    for (auto v : {1,0,1}) packet.writeUInt8(v);
    game::NameQueryResponseData data;
    const auto parse = [&](network::Packet p) {
        return game::NameQueryResponseParser::parse(p, data);
    };
    REQUIRE(parse(packet));
    CHECK_FALSE(data.declinedNames);
    auto absent = packet;
    absent.writeUInt8(0);
    packet.writeUInt8(1);
    const game::NameCases forms{"Зунара","Зунару","Зунара","Зунаром","Зунаре"};
    const auto checkBadTail = [&](network::Packet p) {
        data.declinedNames = forms; // A reused reply must not keep stale cases.
        REQUIRE(parse(p));
        CHECK(data.name == "Зунар");
        CHECK(data.guid == 3);
        CHECK(data.race == 1);
        CHECK(data.gender == 0);
        CHECK(data.classId == 1);
        CHECK_FALSE(data.declinedNames);
    };
    for (const auto& bad : {std::string{}, std::string(61, 'a'), std::string("a|b")}) {
        auto malformed = packet;
        for (size_t i = 0; i < forms.size(); ++i)
            malformed.writeString(i == 2 ? bad : forms[i]);
        checkBadTail(malformed);
    }
    for (const auto& form : forms) {
        checkBadTail(packet);
        packet.writeString(form);
    }
    auto bytes = packet.getData();
    bytes.pop_back();
    checkBadTail(network::Packet(0x51, bytes));
    REQUIRE(parse(packet));
    CHECK(data.guid == 3);
    CHECK(data.name == "Зунар");
    REQUIRE(data.declinedNames);
    CHECK(*data.declinedNames == forms);
    CHECK(parse(absent));
    CHECK_FALSE(data.declinedNames);
}
