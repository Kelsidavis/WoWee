#include "core/scene_packets.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <initializer_list>
#include <stdexcept>

#include <glm/glm.hpp>

#include "game/json_table_scan.hpp"
#include "game/opcode_table.hpp"
#include "game/packed_time.hpp"
#include "game/protocol_constants.hpp"
#include "game/update_object_writer.hpp"

namespace wowee::core {

namespace {

using game::ObjectType;
using game::Opcode;
using game::UF;
using game::UpdateObjectWriter;
using Kind = SceneThing::Kind;

constexpr uint32_t kOpen = 0;
constexpr uint32_t kShut = 1;

constexpr uint64_t kPlayerGuid = 0x10000;

/// Each thing is the only one of its template, so its number is its entry too.
uint32_t entryOf(size_t index) { return static_cast<uint32_t>(index) + 1; }

uint64_t guidOf(const SceneThing& thing, size_t index) {
    const uint64_t entry = entryOf(index);
    switch (thing.kind) {
        case Kind::Creature: return (0xF130ull << 48) | (entry << 24) | entry;
        case Kind::Object:   return (0xF110ull << 48) | (entry << 24) | entry;
        case Kind::Player:   break;
    }
    return entry;
}

/// The same thing worn by two is one item, and each display is worn one way.
uint32_t itemOf(const SceneGear& worn) { return worn.display; }

uint64_t itemGuidOf(const SceneGear& worn) { return (0x4000ull << 48) | (worn.slot + 1); }

UpdateObjectWriter::Fields namedFields(const SceneFields& from) {
    UpdateObjectWriter::Fields fields;
    for (const auto& [name, value] : from) {
        if (const auto field = game::UpdateFieldTable::fieldByName(name)) {
            fields[*field] = value;
        } else if (uint32_t index = 0; game::parseTableNumber(name, index) && index < 0xFFFF) {
            fields[UpdateObjectWriter::Field(static_cast<uint16_t>(index))] = value;
        } else {
            throw std::invalid_argument("no update field is called '" + name + "'");
        }
    }
    return fields;
}

UpdateObjectWriter::Fields unitFields(const SceneThing& thing) {
    constexpr uint32_t kHealth = 100;
    constexpr uint32_t kFriendly = 35;  // the faction template that is everybody's friend
    return {{UF::OBJECT_FIELD_SCALE_X, std::bit_cast<uint32_t>(thing.scale)},
            {UF::UNIT_FIELD_HEALTH, thing.dead ? 0 : kHealth},
            {UF::UNIT_FIELD_MAXHEALTH, kHealth},
            {UF::UNIT_FIELD_LEVEL, 1},
            {UF::UNIT_FIELD_FACTIONTEMPLATE, kFriendly}};
}

UpdateObjectWriter::Fields usualFieldsOf(const SceneThing& thing, size_t index) {
    if (thing.kind == Kind::Object) {
        return {{UF::OBJECT_FIELD_ENTRY, entryOf(index)},
                {UF::OBJECT_FIELD_SCALE_X, std::bit_cast<uint32_t>(thing.scale)},
                {UF::GAMEOBJECT_DISPLAYID, thing.display},
                {UF::GAMEOBJECT_BYTES_1, kShut | thing.objectType << 8}};
    }
    auto fields = unitFields(thing);
    if (thing.kind == Kind::Creature) {
        fields[UF::OBJECT_FIELD_ENTRY] = entryOf(index);
        fields[UF::UNIT_FIELD_DISPLAYID] = thing.display;
        // UNIT_VIRTUAL_ITEM_SLOT_ID, which the field table has no name for.
        if (thing.weapon) fields[UpdateObjectWriter::Field(uint16_t{56})] = thing.weapon;
    } else {
        const auto& look = thing.look;
        fields[UF::UNIT_FIELD_BYTES_0] = thing.race | game::CLASS_WARRIOR << 8 | thing.sex << 16;
        fields[UF::PLAYER_BYTES] = look[0] | look[1] << 8 | look[2] << 16 | look[3] << 24;
        fields[UF::PLAYER_BYTES_2] = look[4];
        // The client goes by race and sex, and only wants there to be one.
        fields[UF::UNIT_FIELD_DISPLAYID] = 1;
        if (thing.mount) fields[UF::UNIT_FIELD_MOUNTDISPLAYID] = thing.mount;
        // PLAYER_VISIBLE_ITEM_1_ENTRYID, also without a name; two fields each.
        for (const SceneGear& worn : thing.gear) {
            fields[UpdateObjectWriter::Field(static_cast<uint16_t>(283 + 2 * worn.slot))] =
                itemOf(worn);
        }
    }
    return fields;
}

UpdateObjectWriter::Fields fieldsOf(const SceneThing& thing, size_t index) {
    auto fields = namedFields(thing.fields);
    fields.merge(usualFieldsOf(thing, index));  // leaves what is there
    return fields;
}

ObjectType typeOf(const SceneThing& thing) {
    switch (thing.kind) {
        case Kind::Creature: return ObjectType::UNIT;
        case Kind::Player:   return ObjectType::PLAYER;
        case Kind::Object:   break;
    }
    return ObjectType::GAMEOBJECT;
}

/// The answer to the question the client asks about an object it has not seen.
network::Packet objectTemplate(const SceneThing& thing, size_t index) {
    network::Packet packet(game::wireOpcode(Opcode::SMSG_GAMEOBJECT_QUERY_RESPONSE));
    packet.writeUInt32(entryOf(index));
    packet.writeUInt32(thing.objectType);
    packet.writeUInt32(thing.display);
    constexpr int kStrings = 7;    // four names, then icon, caption and one unknown
    constexpr int kNumbers = 24 + 1 + 6;  // data, size, quest items
    for (int i = 0; i < kStrings; ++i) packet.writeString("");
    for (int i = 0; i < kNumbers; ++i) packet.writeUInt32(0);
    return packet;
}

/// The answer about an item: what it looks like and where it goes.
network::Packet itemTemplate(const SceneGear& worn) {
    network::Packet packet(game::wireOpcode(Opcode::SMSG_ITEM_QUERY_SINGLE_RESPONSE));
    const auto zeros = [&](int count) {
        for (int i = 0; i < count; ++i) packet.writeUInt32(0);
    };
    packet.writeUInt32(itemOf(worn));
    zeros(3);  // class, subclass, sound
    packet.writeString("worn");
    for (int i = 0; i < 3; ++i) packet.writeString("");
    packet.writeUInt32(worn.display);
    zeros(1 + 2 + 3);  // quality, flags, count and prices
    packet.writeUInt32(worn.inventoryType);
    zeros(100);  // who may use it and what it does
    return packet;
}

/// Puts one value of a packet behind the others.
struct ValueWriter {
    network::Packet& packet;
    const Scene& scene;
    void operator()(uint8_t value) const { packet.writeUInt8(value); }
    void operator()(uint16_t value) const { packet.writeUInt16(value); }
    void operator()(uint32_t value) const { packet.writeUInt32(value); }
    void operator()(float value) const { packet.writeFloat(value); }
    void operator()(const std::string& value) const { packet.writeString(value); }
    void operator()(const ScenePacket::Guid& guid) const {
        const uint64_t value = sceneGuid(scene, guid.of);
        if (guid.packed) packet.writePackedGuid(value);
        else packet.writeUInt64(value);
    }
};

} // namespace

network::Packet characterList(const Scene& scene) {
    const SceneThing& who = scene.player;
    network::Packet packet(game::wireOpcode(Opcode::SMSG_CHAR_ENUM));
    const auto bytes = [&](std::initializer_list<uint32_t> values) {
        for (const uint32_t value : values) packet.writeUInt8(static_cast<uint8_t>(value));
    };
    packet.writeUInt8(1);
    packet.writeUInt64(kPlayerGuid);
    packet.writeString("Player");
    bytes({who.race, game::CLASS_WARRIOR, who.sex, who.look[0], who.look[1], who.look[2], who.look[3], who.look[4], 1});
    // Where they are, their guild, flags and pet, and what they wear: all of it
    // is said again on entering the world.
    constexpr size_t kPlace = 5 * 4, kGuildAndFlags = 3 * 4 + 1, kPet = 3 * 4, kWorn = 23 * 9;
    for (size_t i = 0; i < kPlace + kGuildAndFlags + kPet + kWorn; ++i) packet.writeUInt8(0);
    return packet;
}

network::Packet arrival(const Scene& scene) {
    const SceneView& first = scene.views.front();
    network::Packet packet(game::wireOpcode(Opcode::SMSG_LOGIN_VERIFY_WORLD));
    packet.writeUInt32(scene.mapId);
    for (const float value : {first.eye.x, first.eye.y, first.eye.z, glm::radians(first.facingDeg)}) {
        packet.writeFloat(value);
    }
    return packet;
}

std::vector<network::Packet> packetsForThings(const Scene& scene) {
    std::vector<network::Packet> packets;
    for (size_t i = 0; i < scene.things.size(); ++i) {
        const SceneThing& thing = scene.things[i];
        if (thing.kind == Kind::Object) packets.push_back(objectTemplate(thing, i));
        for (const SceneGear& worn : thing.gear) packets.push_back(itemTemplate(worn));
        packets.push_back(UpdateObjectWriter()
                              .create(guidOf(thing, i), typeOf(thing), fieldsOf(thing, i), false,
                                      thing.at, glm::radians(thing.facingDeg))
                              .packet());
    }

    // What others wear is told by its entry. The player has the items.
    const SceneThing& player = scene.player;
    auto fields = fieldsOf(player, 0);
    const auto pack = game::fieldIndex(UF::PLAYER_FIELD_INV_SLOT_HEAD);
    for (const SceneGear& worn : player.gear) {
        packets.push_back(itemTemplate(worn));
        const uint64_t guid = itemGuidOf(worn);
        // ITEM_FIELD_ENCHANTMENT_1_1, which the field table has no name for.
        const UpdateObjectWriter::Field enchant(uint16_t{22});
        packets.push_back(UpdateObjectWriter()
                              .create(guid, ObjectType::ITEM, {{UF::OBJECT_FIELD_ENTRY, itemOf(worn)},
                                                               {enchant, worn.enchant}})
                              .packet());
        const auto slot = static_cast<uint16_t>(pack + 2 * worn.slot);
        fields[UpdateObjectWriter::Field(slot)] = static_cast<uint32_t>(guid);
        fields[UpdateObjectWriter::Field(static_cast<uint16_t>(slot + 1))] = static_cast<uint32_t>(guid >> 32);
    }
    packets.push_back(UpdateObjectWriter()
                          .create(kPlayerGuid, ObjectType::PLAYER, fields, true, scene.views.front().eye)
                          .packet());
    return packets;
}

std::vector<network::Packet> packetsForView(const Scene& scene, const SceneView& view) {
    const int minutes = static_cast<int>(std::lround(view.hour * 60.0f)) % (24 * 60);
    game::WowDate when;
    when.hour = minutes / 60;
    when.minute = minutes % 60;
    network::Packet time(game::wireOpcode(Opcode::SMSG_LOGIN_SETTIMESPEED));
    time.writeUInt32(game::packWowPackedTime(when));
    time.writeFloat(0.0f);  // and it stays that late

    network::Packet weather(game::wireOpcode(Opcode::SMSG_WEATHER));
    weather.writeUInt32(view.weather);
    // Fine weather has no strength: the sky would cloud over.
    weather.writeFloat(view.weather == 0 ? 0.0f : view.weatherStrength);
    weather.writeUInt8(1);

    std::vector<network::Packet> packets{std::move(time), std::move(weather)};
    for (size_t i = 0; i < scene.things.size(); ++i) {
        const SceneThing& thing = scene.things[i];
        if (thing.kind != Kind::Object || thing.name.empty()) continue;
        const bool open = std::ranges::find(view.open, thing.name) != view.open.end();
        packets.push_back(
            UpdateObjectWriter()
                .values(guidOf(thing, i), {{UF::GAMEOBJECT_BYTES_1,
                                            (open ? kOpen : kShut) | thing.objectType << 8}})
                .packet());
    }
    return packets;
}

std::vector<network::Packet> packetsDuringView(const Scene& scene, const SceneView& view) {
    std::vector<network::Packet> packets;
    for (const auto& [name, fields] : view.fields) {
        packets.push_back(
            UpdateObjectWriter().values(sceneGuid(scene, name), namedFields(fields)).packet());
    }
    for (const ScenePacket& from : view.packets) {
        const auto opcode = game::OpcodeTable::nameToLogical(from.opcode);
        if (!opcode) throw std::invalid_argument("no packet is called '" + from.opcode + "'");
        network::Packet packet(game::wireOpcode(*opcode));
        for (const auto& value : from.values) std::visit(ValueWriter{packet, scene}, value);
        packets.push_back(std::move(packet));
    }
    return packets;
}

uint64_t sceneGuid(const Scene& scene, const std::string& name) {
    if (name == scene.player.name) return kPlayerGuid;
    for (size_t i = 0; !name.empty() && i < scene.things.size(); ++i) {
        if (scene.things[i].name == name) return guidOf(scene.things[i], i);
    }
    return 0;
}

} // namespace wowee::core
