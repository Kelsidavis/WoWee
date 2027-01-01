#pragma once

#include "game/protocol_constants.hpp"

#include <cstdint>

namespace wowee::game {

/// What a right-click on an NPC asks the server for.
enum class NpcRequest : std::uint8_t {
    GossipHello,
    QuestgiverHello,
    BindHome,
    ListInventory,
    TaxiNodes,
    TrainerList,
    ShowBank,
    PetitionList,
    AuctionHello,
    StabledPets,
    BattlemasterHello,
};

/// TrinityCore answers a gossip hello only for an NPC with the gossip flag, and
/// says nothing otherwise, so one without it is asked for its service directly.
/// Classic numbers the flags differently, and its cores answer a hello from any
/// NPC, so there it is always the hello.
[[nodiscard]] inline NpcRequest npcRequestFor(std::uint32_t npcFlags, bool classicLike) {
    if (classicLike || (npcFlags & NPC_FLAG_GOSSIP)) return NpcRequest::GossipHello;
    // The server builds the whole menu for a questgiver, so that one is first.
    if (npcFlags & NPC_FLAG_QUESTGIVER)    return NpcRequest::QuestgiverHello;
    if (npcFlags & NPC_FLAG_INNKEEPER)     return NpcRequest::BindHome;
    if (npcFlags & NPC_FLAG_ANY_VENDOR)    return NpcRequest::ListInventory;
    if (npcFlags & NPC_FLAG_FLIGHT_MASTER) return NpcRequest::TaxiNodes;
    if (npcFlags & NPC_FLAG_TRAINER)       return NpcRequest::TrainerList;
    if (npcFlags & NPC_FLAG_BANKER)        return NpcRequest::ShowBank;
    if (npcFlags & NPC_FLAG_PETITIONER)    return NpcRequest::PetitionList;
    if (npcFlags & NPC_FLAG_AUCTIONEER)    return NpcRequest::AuctionHello;
    if (npcFlags & NPC_FLAG_STABLEMASTER)  return NpcRequest::StabledPets;
    if (npcFlags & NPC_FLAG_BATTLEMASTER)  return NpcRequest::BattlemasterHello;
    return NpcRequest::GossipHello;
}

} // namespace wowee::game
