#include "core/scene_file.hpp"

#include <algorithm>
#include <bit>
#include <cctype>
#include <stdexcept>
#include <string>
#include <utility>

#include <nlohmann/json.hpp>

#include "game/inventory.hpp"

namespace wowee::core {

namespace {

/// A view's name becomes a file name, so it may not lead anywhere else.
bool isPlainName(const std::string& name) {
    return !name.empty() && std::all_of(name.begin(), name.end(), [](unsigned char c) {
        return std::isalnum(c) || c == '-' || c == '_';
    });
}

glm::vec3 parsePlace(const nlohmann::json& from) {
    // at() on each: a list of two numbers is an error, not a zero.
    return {from.at(0).get<float>(), from.at(1).get<float>(), from.at(2).get<float>()};
}

/// The server's WeatherState at its strongest, by the word a scene uses.
uint32_t parseWeather(const std::string& word) {
    if (word == "fine") return 0;
    if (word == "rain") return 5;
    if (word == "snow") return 8;
    if (word == "storm") return 86;
    throw std::invalid_argument("weather '" + word + "' is not fine, rain, snow or storm");
}

/// `{"head": 45888, "one_hand": {"display": 12, "enchant": 1}}`; a number alone
/// is the display.
std::vector<SceneGear> parseGear(const nlohmann::json& from) {
    namespace Type = game::InvType;
    struct Kind {
        const char* word;
        uint8_t type;
    };
    constexpr Kind kKinds[] = {
        {"head", Type::HEAD},     {"shoulders", Type::SHOULDERS}, {"shirt", Type::SHIRT},
        {"chest", Type::CHEST},   {"robe", Type::ROBE},           {"waist", Type::WAIST},
        {"legs", Type::LEGS},     {"feet", Type::FEET},           {"wrists", Type::WRISTS},
        {"hands", Type::HANDS},   {"back", Type::BACK},           {"tabard", Type::TABARD},
        {"one_hand", Type::ONE_HAND}, {"two_hand", Type::TWO_HAND}, {"shield", Type::SHIELD},
    };
    std::vector<SceneGear> gear;
    for (const auto& [word, worn] : from.items()) {
        const auto* kind = std::ranges::find_if(kKinds, [&](const Kind& k) { return word == k.word; });
        if (kind == std::end(kKinds)) throw std::invalid_argument("nobody wears '" + word + "'");
        gear.push_back({.slot = static_cast<uint32_t>(game::comparableEquipSlots(kind->type).front()),
                        .inventoryType = kind->type,
                        .display = (worn.is_object() ? worn.at("display") : worn).get<uint32_t>(),
                        .enchant = worn.is_object() ? worn.value("enchant", 0u) : 0u});
    }
    return gear;
}

/// A number with a decimal point is a float, and goes in with its bits.
uint32_t parseNumber(const nlohmann::json& from) {
    return from.is_number_float() ? std::bit_cast<uint32_t>(from.get<float>()) : from.get<uint32_t>();
}

SceneFields parseFields(const nlohmann::json& from) {
    SceneFields fields;
    for (const auto& [name, value] : from.items()) fields[name] = parseNumber(value);
    return fields;
}

/// A number that a smaller type has to hold.
template <typename Small>
Small parseSmall(const nlohmann::json& from) {
    const auto number = from.get<int64_t>();
    if (!std::in_range<Small>(number)) {
        throw std::invalid_argument(std::to_string(number) + " does not fit into " +
                                    std::to_string(sizeof(Small) * 8) + " bits");
    }
    return static_cast<Small>(number);
}

/// `["SMSG_EMOTE", 10, {"guid": "dancer"}]`: whole numbers take four bytes, as
/// do those with a decimal point, and a type stands in front of anything else.
ScenePacket parsePacket(const nlohmann::json& from) {
    ScenePacket packet;
    packet.opcode = from.at(0).get<std::string>();
    for (size_t i = 1; i < from.size(); ++i) {
        const auto& value = from[i];
        if (value.is_string()) {
            packet.values.emplace_back(value.get<std::string>());
        } else if (value.is_number_float()) {
            packet.values.emplace_back(value.get<float>());
        } else if (!value.is_object()) {
            packet.values.emplace_back(value.get<uint32_t>());
        } else if (value.contains("u8")) {
            packet.values.emplace_back(parseSmall<uint8_t>(value.at("u8")));
        } else if (value.contains("u16")) {
            packet.values.emplace_back(parseSmall<uint16_t>(value.at("u16")));
        } else if (value.contains("packed")) {
            packet.values.emplace_back(ScenePacket::Guid{value.at("packed").get<std::string>(), true});
        } else {
            packet.values.emplace_back(ScenePacket::Guid{value.at("guid").get<std::string>(), false});
        }
    }
    return packet;
}

SceneThing parseThing(const nlohmann::json& from, SceneThing::Kind kind) {
    SceneThing thing;
    thing.kind = kind;
    thing.name = from.value("name", thing.name);
    thing.at = parsePlace(from.at("at"));
    thing.facingDeg = from.value("facing", thing.facingDeg);
    thing.scale = from.value("scale", thing.scale);
    thing.dead = from.value("dead", thing.dead);
    if (from.contains("fields")) thing.fields = parseFields(from.at("fields"));
    if (kind == SceneThing::Kind::Player) {
        thing.race = from.at("race").get<uint32_t>();
        thing.sex = from.value("sex", thing.sex);
        thing.look = from.value("look", thing.look);
        thing.mount = from.value("mount", thing.mount);
        if (from.contains("gear")) thing.gear = parseGear(from.at("gear"));
    } else {
        thing.display = from.at("display").get<uint32_t>();
        thing.weapon = from.value("weapon", thing.weapon);
        thing.objectType = from.value("type", thing.objectType);
    }
    return thing;
}

const SceneThing* findThing(const Scene& scene, const std::string& name) {
    if (name == scene.player.name) return &scene.player;
    const auto found = std::ranges::find(scene.things, name, &SceneThing::name);
    return name.empty() || found == scene.things.end() ? nullptr : &*found;
}

SceneView parseView(const nlohmann::json& from, const Scene& scene, float sceneHour) {
    SceneView view;
    view.name = from.at("name").get<std::string>();
    view.follows = from.value("follows", view.follows);
    const auto refuse = [&](const std::string& why) {
        throw std::invalid_argument("view '" + view.name + "': " + why);
    };
    if (view.follows) {
        // Nothing may have to load in between: how many frames that takes is
        // up to the machine, and time runs in all of them.
        if (scene.views.empty()) refuse("there is no view before it to follow");
        if (from.contains("eye") || from.contains("player")) {
            refuse("it follows another view and stays where that was");
        }
        view.eye = scene.views.back().eye;
        view.thirdPerson = scene.views.back().thirdPerson;
    } else {
        view.thirdPerson = from.contains("player");
        view.eye = parsePlace(from.at(view.thirdPerson ? "player" : "eye"));
    }
    view.facingDeg = from.value("facing", view.facingDeg);
    view.pitchDeg = from.value("pitch", view.pitchDeg);
    view.fovDeg = from.value("fov", view.fovDeg);
    view.hour = from.value("hour", sceneHour);
    view.weather = parseWeather(from.value("weather", "fine"));
    view.weatherStrength = from.value("strength", view.weatherStrength);
    view.open = from.value("open", view.open);
    view.target = from.value("target", view.target);
    view.seconds = from.value("seconds", view.seconds);
    if (from.contains("fields")) {
        for (const auto& [name, fields] : from.at("fields").items()) view.fields[name] = parseFields(fields);
    }
    if (from.contains("packets")) {
        for (const auto& packet : from.at("packets")) view.packets.push_back(parsePacket(packet));
    }
    view.keys = from.value("keys", view.keys);
    if (from.contains("mouse")) {
        view.mouse = {from.at("mouse").at(0).get<float>(), from.at("mouse").at(1).get<float>()};
    }
    view.rightClick = from.value("right_click", view.rightClick);

    if (!isPlainName(view.name)) refuse("the name is not letters, digits, - and _");
    if (!(view.fovDeg > 0.0f && view.fovDeg < 180.0f)) refuse("fov is not between 0 and 180");
    if (!(view.hour >= 0.0f && view.hour < 24.0f)) refuse("hour is not between 0 and 24");
    if (!(view.seconds >= 0.0f && view.seconds <= 60.0f)) refuse("seconds is not between 0 and 60");
    if (view.mouse && !scene.interface) refuse("only the interface has a mouse");
    if (view.rightClick && !view.mouse) refuse("a click needs a mouse");
    const auto require = [&](const std::string& name) {
        const SceneThing* thing = findThing(scene, name);
        if (!thing) refuse("there is no '" + name + "'");
        return thing;
    };
    for (const std::string& name : view.open) {
        if (require(name)->kind != SceneThing::Kind::Object) refuse("'" + name + "' cannot be opened");
    }
    if (!view.target.empty() && require(view.target)->kind == SceneThing::Kind::Object) {
        refuse("'" + view.target + "' cannot be selected");
    }
    for (const auto& [name, fields] : view.fields) require(name);
    for (const ScenePacket& packet : view.packets) {
        for (const auto& value : packet.values) {
            if (const auto* guid = std::get_if<ScenePacket::Guid>(&value)) require(guid->of);
        }
    }
    return view;
}

Scene parse(const std::string& text) {
    const auto json = nlohmann::json::parse(text);
    Scene scene;
    scene.mapId = json.at("map").get<uint32_t>();
    scene.interface = json.value("interface", scene.interface);
    const auto things = [&](const char* key, SceneThing::Kind kind) {
        if (!json.contains(key)) return;
        for (const auto& from : json.at(key)) scene.things.push_back(parseThing(from, kind));
    };
    things("creatures", SceneThing::Kind::Creature);
    things("players", SceneThing::Kind::Player);
    things("objects", SceneThing::Kind::Object);
    if (json.contains("player")) {
        auto player = json.at("player");
        player["name"] = scene.player.name;
        player["at"] = {0, 0, 0};
        scene.player = parseThing(player, SceneThing::Kind::Player);
    }
    for (const auto& from : json.at("views")) {
        SceneView view = parseView(from, scene, json.value("hour", SceneView{}.hour));
        if (std::any_of(scene.views.begin(), scene.views.end(),
                        [&](const SceneView& other) { return other.name == view.name; })) {
            throw std::invalid_argument("two views named '" + view.name + "'");
        }
        scene.views.push_back(std::move(view));
    }
    if (scene.views.empty()) throw std::invalid_argument("no views");
    return scene;
}

} // namespace

std::optional<Scene> parseScene(const std::string& text, std::string& error) {
    try {
        return parse(text);
    } catch (const std::exception& e) {
        error = e.what();
        return std::nullopt;
    }
}

} // namespace wowee::core
