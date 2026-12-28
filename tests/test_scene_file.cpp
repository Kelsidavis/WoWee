// The scene files of the picture tests, and the clock those tests stop.
//
// The pictures need a software Vulkan driver, some also the game's data. Whether
// the client can still read the scenes is checked here, which needs nothing.

#include "catch_amalgamated.hpp"

#include <bit>
#include <filesystem>
#include <string>

#include "core/app_clock.hpp"
#include "core/scene_file.hpp"
#include "game/inventory.hpp"
#include "game/weather_state.hpp"
#include "test_support.hpp"

using wowee::core::parseScene;
using wowee::core::ScenePacket;
using wowee::core::SceneThing;
using wowee::game::EquipSlot;
namespace InvType = wowee::game::InvType;
using wowee::test::slurp;
using wowee::test::sourceRoot;

namespace {

/// Why a text is not a scene, or "" when it is one.
std::string complaint(const std::string& text) {
    std::string error;
    const auto scene = parseScene(text, error);
    REQUIRE(scene.has_value() == error.empty());
    return error;
}

std::string withViews(const std::string& views) {
    return R"({"map": 0, "views": [)" + views + "]}";
}

} // namespace

TEST_CASE("A scene is read with its views in order", "[scene]") {
    std::string error;
    const auto scene = parseScene(R"({
        "map": 389, "hour": 22.5, "settings": {"for": "the test"},
        "views": [
            {"name": "way-in", "eye": [3.5, -14, 15], "facing": 240, "pitch": -3, "fov": 50},
            {"name": "plain", "eye": [1, 2, 3]}
        ]})", error);
    REQUIRE(scene);
    CHECK(error.empty());
    CHECK(scene->mapId == 389);
    REQUIRE(scene->views.size() == 2);

    const auto& first = scene->views[0];
    CHECK(first.name == "way-in");
    CHECK(first.eye == glm::vec3(3.5f, -14.0f, 15.0f));
    CHECK(first.facingDeg == 240.0f);
    CHECK(first.pitchDeg == -3.0f);
    CHECK(first.fovDeg == 50.0f);
    CHECK(first.hour == 22.5f);
    CHECK(first.weather == 0);
    CHECK_FALSE(first.follows);

    const auto& second = scene->views[1];
    CHECK(second.facingDeg == 0.0f);
    CHECK(second.pitchDeg == 0.0f);
    CHECK(second.fovDeg == 70.0f);
}

TEST_CASE("A scene says who is there and what happens to them", "[scene]") {
    std::string error;
    const auto scene = parseScene(R"({
        "map": 0,
        "creatures": [{"name": "guard", "display": 3167, "at": [1, 2, 3], "facing": 90,
                       "weapon": 1899, "scale": 2}],
        "players": [{"race": 4, "sex": 1, "look": [1, 2, 3, 4, 5], "mount": 207, "at": [4, 5, 6],
                     "gear": {"head": 45888, "shield": 1685}}],
        "objects": [{"name": "door", "display": 411, "at": [7, 8, 9]}],
        "views": [
            {"name": "shut", "eye": [0, 0, 0], "hour": 3, "weather": "snow", "strength": 0.5},
            {"name": "open", "follows": true, "facing": 180, "open": ["door"], "target": "guard"}
        ]})", error);
    REQUIRE(error.empty());
    REQUIRE(scene);
    REQUIRE(scene->things.size() == 3);

    const auto& guard = scene->things[0];
    CHECK(guard.kind == SceneThing::Kind::Creature);
    CHECK(guard.display == 3167);
    CHECK(guard.at == glm::vec3(1.0f, 2.0f, 3.0f));
    CHECK(guard.facingDeg == 90.0f);
    CHECK(guard.weapon == 1899);
    CHECK(guard.scale == 2.0f);
    const auto& elf = scene->things[1];
    CHECK(elf.kind == SceneThing::Kind::Player);
    CHECK(elf.race == 4);
    CHECK(elf.look == std::array<uint32_t, 5>{1, 2, 3, 4, 5});
    CHECK(elf.mount == 207);
    REQUIRE(elf.gear.size() == 2);
    CHECK(elf.gear[0].slot == uint32_t(EquipSlot::HEAD));
    CHECK(elf.gear[0].inventoryType == InvType::HEAD);
    CHECK(elf.gear[0].display == 45888);
    CHECK(elf.gear[1].slot == uint32_t(EquipSlot::OFF_HAND));
    CHECK(elf.gear[1].inventoryType == InvType::SHIELD);
    CHECK(scene->things[2].kind == SceneThing::Kind::Object);

    CHECK(scene->views[0].hour == 3.0f);
    CHECK(wowee::game::weatherKind(scene->views[0].weather) == wowee::game::WeatherKind::SNOW);
    CHECK(scene->views[0].weatherStrength == 0.5f);
    CHECK(scene->views[0].open.empty());
    CHECK(scene->views[1].follows);
    CHECK(scene->views[1].eye == scene->views[0].eye);
    CHECK(scene->views[1].open == std::vector<std::string>{"door"});
    CHECK(scene->views[1].target == "guard");
}

TEST_CASE("A scene says what the player does and what the server sends", "[scene]") {
    std::string error;
    const auto scene = parseScene(R"({
        "map": 0,
        "player": {"race": 1, "gear": {"chest": 1, "one_hand": {"display": 12, "enchant": 3}}},
        "creatures": [{"name": "beast", "display": 1, "at": [1, 2, 3], "fields": {"UNIT_FIELD_LEVEL": 5}}],
        "views": [
            {"name": "running", "player": [7, 8, 9], "seconds": 1.5, "keys": ["W", "SPACE"]},
            {"name": "striking", "follows": true,
             "fields": {"player": {"UNIT_FIELD_HEALTH": 0, "OBJECT_FIELD_SCALE_X": 2.0}},
             "packets": [["SMSG_EMOTE", 10, 1.5, {"u8": 2}, {"u16": 3}, "text", {"guid": "beast"}, {"packed": "player"}]]}
        ]})", error);
    REQUIRE(error.empty());
    REQUIRE(scene);
    REQUIRE(scene->player.gear.size() == 2);
    CHECK(scene->player.gear[0].enchant == 0);
    CHECK(scene->player.gear[1].display == 12);
    CHECK(scene->player.gear[1].enchant == 3);
    CHECK(scene->things[0].fields.at("UNIT_FIELD_LEVEL") == 5);

    const auto& running = scene->views[0];
    CHECK(running.thirdPerson);
    CHECK(running.eye == glm::vec3(7.0f, 8.0f, 9.0f));
    CHECK(running.seconds == 1.5f);
    CHECK(running.keys == std::vector<std::string>{"W", "SPACE"});

    const auto& striking = scene->views[1];
    CHECK(striking.thirdPerson);
    CHECK(striking.eye == running.eye);
    CHECK(striking.keys.empty());
    CHECK(striking.fields.at("player").at("UNIT_FIELD_HEALTH") == 0);
    CHECK(striking.fields.at("player").at("OBJECT_FIELD_SCALE_X") == std::bit_cast<uint32_t>(2.0f));
    REQUIRE(striking.packets.size() == 1);
    CHECK(striking.packets[0].opcode == "SMSG_EMOTE");
    const auto& values = striking.packets[0].values;
    REQUIRE(values.size() == 7);
    CHECK(std::get<uint32_t>(values[0]) == 10);
    CHECK(std::get<float>(values[1]) == 1.5f);
    CHECK(std::get<uint8_t>(values[2]) == 2);
    CHECK(std::get<uint16_t>(values[3]) == 3);
    CHECK(std::get<std::string>(values[4]) == "text");
    CHECK(std::get<ScenePacket::Guid>(values[5]).of == "beast");
    CHECK_FALSE(std::get<ScenePacket::Guid>(values[5]).packed);
    CHECK(std::get<ScenePacket::Guid>(values[6]).packed);
}

TEST_CASE("A scene says whether the interface shows, and what the mouse does in it", "[scene]") {
    std::string error;
    const auto scene = parseScene(R"({
        "map": 0, "interface": true,
        "views": [
            {"name": "pointing", "eye": [1, 2, 3], "mouse": [10, 20]},
            {"name": "clicking", "follows": true, "mouse": [30, 40], "right_click": true},
            {"name": "away", "follows": true}
        ]})", error);
    REQUIRE(error.empty());
    REQUIRE(scene);
    CHECK(scene->interface);
    CHECK(scene->views[0].mouse == glm::vec2(10.0f, 20.0f));
    CHECK_FALSE(scene->views[0].rightClick);
    CHECK(scene->views[1].rightClick);
    CHECK_FALSE(scene->views[2].mouse);
    CHECK_FALSE(scene->views[2].rightClick);

    CHECK_FALSE(parseScene(withViews(R"({"name": "a", "eye": [1, 2, 3]})"), error)->interface);
    CHECK(complaint(withViews(R"({"name": "a", "eye": [1, 2, 3], "mouse": [10, 20]})")) ==
          "view 'a': only the interface has a mouse");
    CHECK(complaint(R"({"map": 0, "interface": true, "views": [{"name": "a", "eye": [1, 2, 3], "right_click": true}]})") ==
          "view 'a': a click needs a mouse");
}

TEST_CASE("What is not a scene is refused with a reason", "[scene]") {
    const std::string view = R"({"name": "a", "eye": [1, 2, 3]})";
    CHECK(complaint(withViews(view)).empty());

    CHECK_FALSE(complaint("").empty());
    CHECK_FALSE(complaint("[]").empty());
    CHECK_FALSE(complaint(R"({"views": [)" + view + "]}").empty());  // no map
    CHECK(complaint(withViews("")) == "no views");
    CHECK_FALSE(complaint(withViews(R"({"name": "a"})")).empty());
    CHECK_FALSE(complaint(withViews(R"({"name": "a", "eye": [1, 2]})")).empty());
    CHECK(complaint(withViews(view + "," + view)) == "two views named 'a'");
    CHECK_FALSE(complaint(R"({"map": 0, "hour": 24, "views": [)" + view + "]}").empty());
    CHECK_FALSE(complaint(withViews(R"({"name": "a", "eye": [1, 2, 3], "fov": 180})")).empty());
    CHECK_FALSE(complaint(withViews(R"({"name": "a", "eye": [1, 2, 3], "weather": "hail"})")).empty());
    CHECK_FALSE(complaint(withViews(R"({"name": "a", "eye": [1, 2, 3], "open": ["door"]})")).empty());
    CHECK_FALSE(complaint(withViews(R"({"name": "a", "eye": [1, 2, 3], "target": "guard"})")).empty());
    CHECK_FALSE(complaint(withViews(R"({"name": "a", "follows": true})")).empty());
    CHECK_FALSE(complaint(withViews(R"({"name": "a", "eye": [1, 2, 3], "seconds": -1})")).empty());
    CHECK(complaint(withViews(R"({"name": "a", "eye": [1, 2, 3], "fields": {"guard": {}}})")) ==
          "view 'a': there is no 'guard'");
    CHECK(complaint(withViews(R"({"name": "a", "eye": [1, 2, 3], "packets": [["SMSG_EMOTE", 1, {"guid": "guard"}]]})")) ==
          "view 'a': there is no 'guard'");
    CHECK(complaint(withViews(R"({"name": "a", "eye": [1, 2, 3], "packets": [["SMSG_EMOTE", {"u8": 256}]]})")) ==
          "256 does not fit into 8 bits");
    CHECK(complaint(R"({"map": 0, "players": [{"race": 1, "at": [1, 2, 3], "gear": {"hat": 1}}], "views": [)" +
                    view + "]}") == "nobody wears 'hat'");
    CHECK_FALSE(complaint(withViews(view + R"(,{"name": "b", "follows": true, "eye": [1, 2, 3]})")).empty());
}

TEST_CASE("A view's name cannot lead out of the picture folder", "[scene]") {
    for (const char* name : {"", "../a", "a/b", "a.b", "a b"}) {
        CAPTURE(name);
        CHECK_FALSE(complaint(withViews(std::string(R"({"name": ")") + name +
                                        R"(", "eye": [1, 2, 3]})")).empty());
    }
}

TEST_CASE("The scenes in the repository can be read, and are drawn by a test", "[scene]") {
    const std::string cases = slurp("tests/render/render_test.cpp");
    const std::string registered = slurp("tests/CMakeLists.txt");
    int scenes = 0;
    for (const auto& entry : std::filesystem::directory_iterator(sourceRoot() + "tests/render")) {
        const std::string name = entry.path().filename().string();
        if (entry.path().extension() != ".json" || name.ends_with(".expected.json")) continue;
        CAPTURE(name);
        CHECK(complaint(slurp("tests/render/" + name)).empty());
        const std::string scene = entry.path().stem().string();
        CHECK(cases.find("Scene(\"" + scene + "\").check()") != std::string::npos);
        CHECK(registered.find(" " + scene) != std::string::npos);
        ++scenes;
    }
    CHECK(scenes > 0);
}

TEST_CASE("A stopped clock moves only when it is told to", "[clock]") {
    wowee::core::setTestClock(100.0);
    CHECK(wowee::core::appTimeSeconds() == 100.0);
    CHECK(wowee::core::appTimeSeconds() == 100.0);
    wowee::core::advanceTestClock(0.5);
    CHECK(wowee::core::appTimeSeconds() == 100.5);
}
