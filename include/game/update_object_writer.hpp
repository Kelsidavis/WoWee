#pragma once

// SMSG_UPDATE_OBJECT the way a server writes it, in WotLK's layout, for a
// client that has no server: the tests' and the picture tests'.
//
// Fields are keyed by name and resolved through the loaded update field table,
// so the caller states which field it sets rather than which index that is. One
// the table has no name for can be given by its index.

#include <cstdint>
#include <map>
#include <stdexcept>

#include <glm/glm.hpp>

#include "game/entity.hpp"
#include "game/opcode_table.hpp"
#include "game/update_field_table.hpp"
#include "game/world_packets.hpp"
#include "network/packet.hpp"

namespace wowee::game {

class UpdateObjectWriter {
public:
    struct Field {
        Field(UF field) : index(fieldIndex(field)) {
            if (index == 0xFFFF) throw std::logic_error("a field this expansion does not have");
        }
        explicit Field(uint16_t fieldIndex) : index(fieldIndex) {}
        bool operator<(const Field& other) const { return index < other.index; }
        uint16_t index;
    };
    using Fields = std::map<Field, uint32_t>;

    /// An object appearing, laid out as Object::BuildCreateUpdateBlockForPlayer
    /// writes it, but with the movement part cut down to a stationary position
    /// (UPDATEFLAG_STATIONARY_POSITION). `self` is UPDATEFLAG_SELF, the mark on
    /// the receiving player's own block, which adds nothing to the payload.
    UpdateObjectWriter& create(uint64_t guid, ObjectType type, const Fields& fields,
                               bool self = false, const glm::vec3& at = glm::vec3(0.0f),
                               float orientation = 0.0f) {
        ++blocks_;
        body_.writeUInt8(static_cast<uint8_t>(UpdateType::CREATE_OBJECT2));
        body_.writePackedGuid(guid);
        body_.writeUInt8(static_cast<uint8_t>(type));
        body_.writeUInt16(static_cast<uint16_t>(kStationaryPosition | (self ? kSelf : 0)));
        for (const float value : {at.x, at.y, at.z, orientation}) body_.writeFloat(value);
        writeFields(fields);
        return *this;
    }

    /// A ship or a lift: a game object marked UPDATEFLAG_TRANSPORT, which adds
    /// the time along its path.
    UpdateObjectWriter& createTransport(uint64_t guid) {
        ++blocks_;
        body_.writeUInt8(static_cast<uint8_t>(UpdateType::CREATE_OBJECT2));
        body_.writePackedGuid(guid);
        body_.writeUInt8(static_cast<uint8_t>(ObjectType::GAMEOBJECT));
        body_.writeUInt16(kStationaryPosition | kTransport);
        for (int i = 0; i < 4; ++i) body_.writeFloat(0.0f);
        body_.writeUInt32(0);
        writeFields({});
        return *this;
    }

    /// Fields changing on something already there.
    UpdateObjectWriter& values(uint64_t guid, const Fields& fields) {
        ++blocks_;
        body_.writeUInt8(static_cast<uint8_t>(UpdateType::VALUES));
        body_.writePackedGuid(guid);
        writeFields(fields);
        return *this;
    }

    [[nodiscard]] network::Packet packet() const {
        network::Packet p(wireOpcode(Opcode::SMSG_UPDATE_OBJECT));
        p.writeUInt32(blocks_);
        const auto& body = body_.getData();
        p.writeBytes(body.data(), body.size());
        return p;
    }

private:
    static constexpr uint16_t kSelf = 0x0001;
    static constexpr uint16_t kTransport = 0x0002;
    static constexpr uint16_t kStationaryPosition = 0x0040;

    void writeFields(const Fields& fields) {
        const uint8_t maskBlocks =
            fields.empty() ? 0 : static_cast<uint8_t>(fields.rbegin()->first.index / 32 + 1);
        body_.writeUInt8(maskBlocks);
        for (uint8_t b = 0; b < maskBlocks; ++b) {
            uint32_t mask = 0;
            for (const auto& entry : fields)
                if (entry.first.index / 32 == b) mask |= 1u << (entry.first.index % 32);
            body_.writeUInt32(mask);
        }
        for (const auto& entry : fields) body_.writeUInt32(entry.second);
    }

    uint32_t blocks_ = 0;
    network::Packet body_;
};

} // namespace wowee::game
