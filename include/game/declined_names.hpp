#pragma once

#include "game/character.hpp"
#include "game/name_declension.hpp"
#include "network/packet.hpp"

namespace wowee::game {

// WotLK CHAR_ENUM sets this bit both for saved forms and for a realm
// with DeclinedNames disabled.
inline constexpr uint32_t characterFlagDeclined = 0x02000000;

[[nodiscard]] inline bool needsDeclinedNames(const Character& c) {
    if ((c.flags & characterFlagDeclined) || c.name.size() < 2) return false;
    const auto a = static_cast<unsigned char>(c.name[0]);
    const auto b = static_cast<unsigned char>(c.name[1]);
    return (a == 0xd0 && (b == 0x81 || (b >= 0x90 && b <= 0xbf))) ||
           (a == 0xd1 && ((b <= 0x8f && b >= 0x80) || b == 0x91));
}

struct DeclinedNamesRequest {
    enum class State { Idle, Pending, Accepted, Rejected };
    State state = State::Idle;
    uint64_t guid = 0;

    [[nodiscard]] std::optional<network::Packet> begin(uint16_t opcode, const Character& c, const NameCases& forms) {
        if (state == State::Pending || !opcode || !c.guid || !needsDeclinedNames(c)) return {};
        for (const auto& form : forms) {
            if (form.empty() || form.size() > 60 || form.find('\0') != std::string::npos) return {};
        }
        network::Packet packet(opcode);
        packet.writeUInt64(c.guid);
        packet.writeString(c.name);
        for (const auto& form : forms) packet.writeString(form);
        guid = c.guid;
        state = State::Pending;
        return packet;
    }

    [[nodiscard]] bool receive(network::Packet& packet) {
        if (state != State::Pending || packet.getRemainingSize() != 12) return false;
        const auto result = packet.readUInt32();
        const auto target = packet.readUInt64();
        // AzerothCore can report an error with an empty GUID.
        if (target != guid && (target || !result)) return false;
        state = result ? State::Rejected : State::Accepted;
        return true;
    }
};

} // namespace wowee::game
