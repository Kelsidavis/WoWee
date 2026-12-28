#pragma once

// A scene for the picture tests: where to stand in the world, at what hour,
// and which pictures to take there. See scene_run.hpp for what is done with it
// and "Render tests" in TESTING.md for the file.

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include <glm/glm.hpp>

namespace wowee::core {

// Positions and facings are the ones the game server uses and `.gps` prints, so
// a place found in the game can be copied into a file. Facings are in degrees:
// 0 is north, 90 is west.

/// Update fields by their names in update_fields.json, or by number where they
/// have none there.
using SceneFields = std::map<std::string, uint32_t>;

/// Something a player wears or holds.
struct SceneGear {
    uint32_t slot = 0;           ///< game::EquipSlot
    uint32_t inventoryType = 0;  ///< game::InvType
    uint32_t display = 0;        ///< ItemDisplayInfo row
    uint32_t enchant = 0;        ///< SpellItemEnchantment row; shows on the own player only
};

/// Somebody or something a server would have put there.
struct SceneThing {
    enum class Kind { Creature, Player, Object };
    Kind kind = Kind::Creature;
    std::string name;       ///< what a view calls it by; empty when none does
    glm::vec3 at{0.0f};
    float facingDeg = 0.0f;
    float scale = 1.0f;
    uint32_t display = 0;   ///< CreatureDisplayInfo or GameObjectDisplayInfo row
    uint32_t weapon = 0;    ///< creatures: Item row of what the right hand holds
    uint32_t objectType = 0;  ///< objects: the server's type, 0 is a door
    bool dead = false;
    // Players have no display: the client makes them up from these.
    uint32_t race = 1;
    uint32_t sex = 0;
    std::array<uint32_t, 5> look{};  ///< skin, face, hair, hair colour, beard
    uint32_t mount = 0;     ///< CreatureDisplayInfo row
    std::vector<SceneGear> gear;
    SceneFields fields;     ///< on top of what follows from the rest
};

/// A packet a server would send, field by field.
struct ScenePacket {
    struct Guid {
        std::string of;       ///< a thing's name
        bool packed = false;
    };
    using Value = std::variant<uint8_t, uint16_t, uint32_t, float, std::string, Guid>;
    std::string opcode;
    std::vector<Value> values;
};

/// One picture, and what the world is like while it is taken. The next view
/// starts afresh, except where it `follows` and for `fields` and `packets`.
struct SceneView {
    std::string name;      ///< also the picture's file name
    glm::vec3 eye{0.0f};   ///< where the camera is
    /// The player stands at `eye` instead, and the game's own camera behind them.
    bool thirdPerson = false;
    float facingDeg = 0.0f;
    float pitchDeg = 0.0f;   ///< above the horizon is positive
    float fovDeg = 70.0f;
    float hour = 12.0f;
    uint32_t weather = 0;    ///< the server's WeatherState, see game/weather_state.hpp
    float weatherStrength = 1.0f;
    std::vector<std::string> open;  ///< the objects that stand open
    std::string target;             ///< who the player has selected
    /// Same place as the view before, and time runs on instead of starting over.
    bool follows = false;
    /// World time from the start, or from the view before, to the picture. Three
    /// are enough for smoke to rise and for light to finish easing.
    float seconds = 3.0f;
    /// What happens when that time begins: fields that change, by thing, and
    /// packets. Nothing takes them back.
    std::map<std::string, SceneFields> fields;
    std::vector<ScenePacket> packets;
    std::vector<std::string> keys;  ///< held down meanwhile, by the game's names
    std::optional<glm::vec2> mouse;  ///< where it points, in pixels of the picture
    bool rightClick = false;         ///< there, as the time begins
};

struct Scene {
    uint32_t mapId = 0;
    bool interface = false;  ///< load it, and draw what it places
    std::vector<SceneThing> things;
    /// Seen in third-person views only, and stands where those say.
    SceneThing player{.kind = SceneThing::Kind::Player, .name = "player"};
    std::vector<SceneView> views;  ///< never empty once parsed
};

/// Read a scene from its JSON text, or say in `error` why it is none. Unknown
/// keys are left alone: the test keeps its own in the same file.
[[nodiscard]] std::optional<Scene> parseScene(const std::string& text, std::string& error);

} // namespace wowee::core
