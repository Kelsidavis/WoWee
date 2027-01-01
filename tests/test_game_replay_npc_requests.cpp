// What a right-click on an NPC sends. See game_replay.hpp and npcRequestFor.
#include <catch_amalgamated.hpp>

#include "game_replay.hpp"

#include "game/npc_request.hpp"

using replay::Session;
using replay::UpdateObject;
using wowee::game::Opcode;
using wowee::game::UF;

namespace {

constexpr uint64_t kNpc = 0xF130007003000C2Full;

void clickNpc(Session& s, uint32_t npcFlags) {
    s.receive(UpdateObject().create(kNpc, wowee::game::ObjectType::UNIT,
                                    {{UF::UNIT_FIELD_HEALTH, 100}, {UF::UNIT_NPC_FLAGS, npcFlags}}));
    s.handler().interactWithNpc(kNpc);
}

void checkAsks(uint32_t npcFlags, Opcode expected) {
    CAPTURE(npcFlags);
    Session s;
    clickNpc(s, npcFlags);
    const auto asked = s.sent().of(expected);
    REQUIRE(asked.size() == 1);
    wowee::network::Packet body(0, asked.front().getData());
    CHECK(body.readUInt64() == kNpc);
    CHECK(s.sent().of(Opcode::CMSG_GOSSIP_HELLO).size() ==
          (expected == Opcode::CMSG_GOSSIP_HELLO ? 1u : 0u));
}

}  // namespace

TEST_CASE("an NPC without the gossip flag is asked for its service", "[replay][npc]") {
    using namespace wowee::game;
    checkAsks(NPC_FLAG_BANKER, Opcode::CMSG_BANKER_ACTIVATE);
    checkAsks(NPC_FLAG_QUESTGIVER, Opcode::CMSG_QUESTGIVER_HELLO);
    checkAsks(NPC_FLAG_VENDOR | NPC_FLAG_REPAIR, Opcode::CMSG_LIST_INVENTORY);
    checkAsks(NPC_FLAG_FLIGHT_MASTER, Opcode::CMSG_TAXIQUERYAVAILABLENODES);
    checkAsks(NPC_FLAG_TRAINER, Opcode::CMSG_TRAINER_LIST);
    checkAsks(NPC_FLAG_PETITIONER, Opcode::CMSG_PETITION_SHOWLIST);
    checkAsks(NPC_FLAG_AUCTIONEER, Opcode::MSG_AUCTION_HELLO);
    checkAsks(NPC_FLAG_STABLEMASTER, Opcode::MSG_LIST_STABLED_PETS);
    checkAsks(NPC_FLAG_BATTLEMASTER, Opcode::CMSG_BATTLEMASTER_HELLO);
}

TEST_CASE("an NPC with the gossip flag is greeted", "[replay][npc]") {
    using namespace wowee::game;
    checkAsks(NPC_FLAG_GOSSIP, Opcode::CMSG_GOSSIP_HELLO);
    checkAsks(NPC_FLAG_GOSSIP | NPC_FLAG_BANKER, Opcode::CMSG_GOSSIP_HELLO);
    checkAsks(NPC_FLAG_GOSSIP | NPC_FLAG_INNKEEPER | NPC_FLAG_VENDOR, Opcode::CMSG_GOSSIP_HELLO);
}

TEST_CASE("Classic NPCs are always greeted", "[npc]") {
    using namespace wowee::game;
    // Classic's banker, a vendor's bit in the later numbering.
    CHECK(npcRequestFor(0x100, true) == NpcRequest::GossipHello);
    CHECK(npcRequestFor(NPC_FLAG_BANKER, false) == NpcRequest::ShowBank);
    CHECK(npcRequestFor(NPC_FLAG_INNKEEPER, false) == NpcRequest::BindHome);
}
