// The game's own chat channels: which ones the client asks a realm for, by what
// name and id, and what happens to them at a zone's edge. See game_replay.hpp.
#include <catch_amalgamated.hpp>

#include "addons/lua_engine.hpp"
#include "core/app_clock.hpp"
#include "game_replay.hpp"

#include <string>
#include <utility>
#include <vector>

using replay::Session;
using wowee::game::GameHandlerTestAccess;
using wowee::game::Opcode;
using wowee::network::Packet;

namespace {

constexpr uint32_t kElwynn = 12, kWestfall = 40, kStormwind = 1519;

// SMSG_INIT_WORLD_STATES, which every core sends on a zone change.
Packet zoneStates(uint32_t zone, const std::string& expansion) {
    Packet p(wowee::game::wireOpcode(Opcode::SMSG_INIT_WORLD_STATES));
    p.writeUInt32(0);
    p.writeUInt32(zone);
    if (expansion == "tbc" || expansion == "wotlk") p.writeUInt32(zone);
    p.writeUInt16(0);
    for (int i = 0; i < 2; ++i) p.writeUInt8(0);
    return p;
}

Packet notify(wowee::game::ChannelNotifyType type, const std::string& name) {
    Packet p(wowee::game::wireOpcode(Opcode::SMSG_CHANNEL_NOTIFY));
    p.writeUInt8(static_cast<uint8_t>(type));
    p.writeString(name);
    p.writeUInt8(0);
    p.writeUInt32(0);
    p.writeUInt32(0);
    return p;
}
Packet joined(const std::string& name) {
    return notify(wowee::game::ChannelNotifyType::YOU_JOINED, name);
}
Packet left(const std::string& name) {
    return notify(wowee::game::ChannelNotifyType::YOU_LEFT, name);
}

struct Request {
    uint32_t id;
    std::string name;
    bool operator==(const Request& o) const { return id == o.id && name == o.name; }
};
std::ostream& operator<<(std::ostream& out, const Request& r) {
    return out << r.id << ":" << r.name;
}

// A client in the world, in Elwynn unless it is moved, and what it has asked
// for since the last time anybody looked.
class Player {
public:
    explicit Player(std::string expansion) : expansion_(std::move(expansion)), s_(expansion_.c_str()) {
        GameHandlerTestAccess::nameArea(gh(), kElwynn, "Elwynn Forest");
        GameHandlerTestAccess::nameArea(gh(), kWestfall, "Westfall");
        GameHandlerTestAccess::nameCity(gh(), kStormwind, "Stormwind City");
        gh().chatAutoJoin.local = false;
        gh().autoJoinDefaultChannels();
    }
    wowee::game::GameHandler& gh() { return s_.handler(); }
    void receive(const Packet& p) { s_.receive(p); }
    void arrive(uint32_t zone) { receive(zoneStates(zone, expansion_)); }
    void wait() {
        wowee::core::advanceTestClock(3.0);
        gh().update(0.0f);
    }
    std::vector<Request> joins() { return requests(Opcode::CMSG_JOIN_CHANNEL, joinsSeen_, 2); }
    std::vector<Request> leaves() { return requests(Opcode::CMSG_LEAVE_CHANNEL, leavesSeen_, 0); }
    void accept(const std::vector<Request>& asked) {
        for (const auto& r : asked) receive(joined(r.name));
    }

private:
    std::vector<Request> requests(Opcode opcode, size_t& seen, int flagBytes) {
        const bool hasId = expansion_ == "tbc" || expansion_ == "wotlk";
        std::vector<Request> out;
        const auto packets = s_.sent().of(opcode);
        for (; seen < packets.size(); ++seen) {
            Packet p = packets[seen];
            Request r{};
            if (hasId) {
                r.id = p.readUInt32();
                for (int i = 0; i < flagBytes; ++i) p.readUInt8();
            }
            r.name = p.readString();
            out.push_back(r);
        }
        return out;
    }
    std::string expansion_;
    Session s_;
    size_t joinsSeen_ = 0, leavesSeen_ = 0;
};

using Requests = std::vector<Request>;

}  // namespace

TEST_CASE("the default channels are asked for by id and full name", "[replay][channels]") {
    for (const char* expansion : {"tbc", "wotlk"}) {
        CAPTURE(expansion);
        Player player(expansion);
        // Not before the zone is known.
        CHECK(player.joins().empty());
        player.arrive(kElwynn);
        CHECK(player.joins() == Requests{{1, "General - Elwynn Forest"},
                                         {22, "LocalDefense - Elwynn Forest"},
                                         {26, "LookingForGroup"}});
    }
    for (const char* expansion : {"classic", "turtle"}) {
        CAPTURE(expansion);
        Player player(expansion);
        player.arrive(kElwynn);
        const auto asked = player.joins();
        REQUIRE(asked.size() == 3);
        CHECK(asked[0].name == "General - Elwynn Forest");
        CHECK(asked[1].name == "LocalDefense - Elwynn Forest");
    }
}

TEST_CASE("Trade keeps its number outside a city", "[replay][channels]") {
    Player player("wotlk");
    player.arrive(kElwynn);
    player.accept(player.joins());
    player.receive(joined("mine"));
    CHECK(player.gh().getChannelIndex("General") == 1);
    CHECK(player.gh().getChannelByIndex(2).empty());
    CHECK(player.gh().getChannelIndex("LocalDefense - Elwynn Forest") == 3);
    CHECK(player.gh().getChannelIndex("mine") == 5);

    player.arrive(kStormwind);
    player.wait();
    CHECK(player.joins() == Requests{{2, "Trade - City"}});
    player.receive(joined("Trade - City"));
    CHECK(player.gh().getChannelByIndex(2) == "Trade - City");

    // Player::UpdateLocalChannels on the way out.
    player.receive(left("Trade - City"));
    player.arrive(kWestfall);
    player.wait();
    CHECK(player.leaves().empty());
    CHECK(player.gh().getChannelIndex("Trade") == 0);
    CHECK(player.gh().getChannelIndex("LocalDefense") == 3);
    CHECK(player.gh().getChannelIndex("mine") == 5);
}

// CMaNGOS renames Trade for the zone and keeps the player in it.
TEST_CASE("Trade is left on a realm that keeps it outside a city", "[replay][channels]") {
    Player player("tbc");
    player.arrive(kStormwind);
    player.accept(player.joins());
    player.receive(joined("Trade - Elwynn Forest"));
    CHECK(player.gh().getChannelByIndex(2) == "Trade - Elwynn Forest");
    player.arrive(kElwynn);
    player.wait();
    CHECK(player.leaves() == Requests{{2, "Trade - Elwynn Forest"}});
}

TEST_CASE("a realm that moves the player is left to it", "[replay][channels]") {
    for (const char* expansion : {"classic", "tbc", "wotlk"}) {
        CAPTURE(expansion);
        Player player(expansion);
        player.arrive(kElwynn);
        player.accept(player.joins());
        player.arrive(kWestfall);
        player.receive(joined("General - Westfall"));
        player.receive(joined("LocalDefense - Westfall"));
        player.receive(joined("LookingForGroup - Westfall"));
        CHECK(player.gh().getChannelByIndex(1) == "General - Westfall");
        CHECK(player.gh().getChannelByIndex(3) == "LocalDefense - Westfall");
        CHECK(player.gh().getJoinedChannels().size() == 4);
        player.wait();
        CHECK(player.joins().empty());
        CHECK(player.leaves().empty());
    }
}

// VMaNGOS's Player::UpdateLocalChannels is "Updated client-side".
TEST_CASE("the client moves itself where the realm does not", "[replay][channels]") {
    for (const char* expansion : {"classic", "turtle"}) {
        CAPTURE(expansion);
        Player player(expansion);
        player.arrive(kElwynn);
        player.accept(player.joins());
        player.arrive(kWestfall);
        CHECK(player.joins().empty());   // the realm gets a moment to do it
        player.wait();
        CHECK(player.leaves() == Requests{{0, "General - Elwynn Forest"},
                                          {0, "LocalDefense - Elwynn Forest"}});
        const auto asked = player.joins();
        CHECK(asked == Requests{{0, "General - Westfall"}, {0, "LocalDefense - Westfall"}});
        player.receive(left("General - Elwynn Forest"));
        player.receive(left("LocalDefense - Elwynn Forest"));
        player.accept(asked);
        CHECK(player.gh().getChannelByIndex(1) == "General - Westfall");
        CHECK(player.gh().getChannelByIndex(3) == "LocalDefense - Westfall");
    }
}

TEST_CASE("a channel is joined and left by its short name", "[replay][channels]") {
    Player player("wotlk");
    player.arrive(kElwynn);
    player.accept(player.joins());
    player.gh().leaveChannel("general");
    CHECK(player.leaves() == Requests{{1, "General - Elwynn Forest"}});
    player.receive(left("General - Elwynn Forest"));
    player.arrive(kWestfall);
    player.wait();
    for (const auto& r : player.joins()) CHECK(r.id != 1);

    player.gh().joinChannel("General");
    CHECK(player.joins() == Requests{{1, "General - Westfall"}});
    player.gh().joinChannel("Trade");    // not here, and the realm is not asked
    CHECK(player.joins().empty());
    player.gh().joinChannel("mine", "secret");
    CHECK(player.joins() == Requests{{0, "mine"}});
}

TEST_CASE("the interface is given channels by the names it expects", "[replay][channels]") {
    Player player("wotlk");
    player.arrive(kElwynn);
    player.accept(player.joins());
    wowee::addons::LuaEngine lua;
    REQUIRE(lua.initialize());
    lua.setGameHandler(&player.gh());
    const auto holds = [&](const std::string& expression) {
        CAPTURE(expression);
        CHECK(lua.executeString("assert(" + expression + ")"));
    };
    // Numbers and short names in pairs, without the one Trade is keeping.
    holds("select('#', GetChannelList()) == 6");
    holds("select(2, GetChannelList()) == 'General'");
    holds("select(3, GetChannelList()) == 3");
    holds("select(2, GetChannelName(1)) == 'General - Elwynn Forest'");
    holds("GetChannelName('General') == 1");
    holds("GetChannelName(2) == 0");
    holds("GetChannelDisplayInfo(3) == 'General'");
    // Nil here is an invalid name, and zero a custom channel.
    holds("JoinPermanentChannel('LocalDefense') == 22");
    holds("JoinPermanentChannel('mine') == 0");
}
