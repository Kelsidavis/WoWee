#include "catch_amalgamated.hpp"
#include "game/declined_names.hpp"

using namespace wowee::game;
using wowee::network::Packet;

TEST_CASE("Declension is only requested for Russian names without the realm flag") {
    Character c{};
    for (const char* name : {"Янтарис", "Ёж", "ёлка", "яна"}) {
        c.name = name;
        CHECK(needsDeclinedNames(c));
    }
    c.flags = characterFlagDeclined;
    CHECK_FALSE(needsDeclinedNames(c));
    c.flags = 0;
    for (const char* name : {"", "Zondaff", "Éric", "Ωμέγα"}) {
        c.name = name;
        CHECK_FALSE(needsDeclinedNames(c));
    }
}

TEST_CASE("WotLK sends GUID, base name and five editable C strings before login") {
    Character c{};
    c.guid = 0x0102030405060708ULL;
    c.name = "Янтарис";
    auto forms = declineName(c.name, 2, 1).value();
    DeclinedNamesRequest flow;
    using State = DeclinedNamesRequest::State;
    CHECK_FALSE(flow.begin(0x419, c, {}));
    forms[1] = "Янтарис";
    auto packet = flow.begin(0x419, c, forms);
    REQUIRE(packet.has_value());
    CHECK(packet->getOpcode() == 0x419);
    const char payload[] = "Янтарис\0Янтариса\0Янтарис\0Янтариса\0Янтарисом\0Янтарисе";
    std::vector<uint8_t> expected{8,7,6,5,4,3,2,1};
    expected.insert(expected.end(), payload, payload + sizeof(payload));
    CHECK(packet->getData() == expected);
    CHECK_FALSE(flow.begin(0x419, c, forms));
    Packet shortReply(0x41a);
    shortReply.writeUInt32(0);
    CHECK_FALSE(flow.receive(shortReply));
    Packet wrong(0x41a);
    wrong.writeUInt32(0);
    wrong.writeUInt64(c.guid + 1);
    CHECK_FALSE(flow.receive(wrong));
    CHECK(flow.state == State::Pending);
    Packet error(0x41a);
    error.writeUInt32(1);
    error.writeUInt64(c.guid);
    REQUIRE(flow.receive(error));
    CHECK(flow.state == State::Rejected);
    forms[1] = "Янтарису";
    REQUIRE(flow.begin(0x419, c, forms).has_value());
    Packet ok(0x41a);
    ok.writeUInt32(0);
    ok.writeUInt64(c.guid);
    REQUIRE(flow.receive(ok));
    CHECK(flow.state == State::Accepted);
    ok.setReadPos(0);
    CHECK_FALSE(flow.receive(ok));
}
