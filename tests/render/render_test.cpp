// Places drawn with the real client, and what they should look like; see "Render
// tests" in TESTING.md.
//
// It needs no server, window or graphics card: the client stands in the world by
// itself (include/core/scene_run.hpp) and draws with Mesa's software driver, the
// same picture on every run. The fake_* scenes stand in a world made up here
// (fake_world.hpp); the others need the game's data. What is missing skips the
// test.
//
// <scene>.json has the place and the views, which the client reads, and two keys
// that are read here: "settings" go into its settings.cfg on top of settings()
// below, and "world": "fake" asks for the fake world.
//
// <scene>.expected.json has the average colour of each picture in every cell of a
// grid. After a change that is meant to look different, look at the pictures,
// then write the numbers again:
//
//   WOWEE_RENDER_UPDATE=1 ctest --test-dir build -L render
//
// Each scene is drawn a second time with the optimisations in kSwitches turned
// off: they save work and must not change the picture.

#include "catch_amalgamated.hpp"

#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "client_run.hpp"
#include "core/env_flag.hpp"
#include "fake_world.hpp"
#include "picture.hpp"

namespace fs = std::filesystem;
using namespace wowee::test;
// Keeps the views in the order they are drawn in.
using Json = nlohmann::ordered_json;
using Pictures = std::map<std::string, Picture>;

namespace {

/// Each turns one optimisation off when it is set to 1.
const std::vector<std::string> kSwitches = {
    "WOWEE_WMO_NO_DEPTH_PREPASS",
    "WOWEE_WMO_NO_FRUSTUM_CULL",
    "WOWEE_M2_SHADOW_NO_INSTANCING",
    "WOWEE_M2_CULL_FULL_UPLOAD",
    "WOWEE_SHADOWS_OFF_DRAW_CASTERS",
    "WOWEE_SINGLE_THREAD_RECORD",
    "WOWEE_VK_NO_DYNAMIC_RENDERING",
    "WOWEE_VK_NO_HOST_IMAGE_COPY",
    "WOWEE_RT_FORCE_SOFTWARE",
    "WOWEE_VK_NO_UPLOAD_BATCH",
    "WOWEE_GRASS_NOCULL",
    // One thread instead of several.
    "WOWEE_CHAR_ANIM_THREADS",
    "WOWEE_M2_ANIM_THREADS",
    "WOWEE_TERRAIN_WORKERS",
};

/// The odd pixel along an edge that an optimisation may round differently.
constexpr size_t kStrayPixels = 20;

/// All a picture depends on, so that changing one of the client's defaults does
/// not change every picture. No multisampling: the software driver has 4x and not
/// the 2x the client asks for. Ground clutter as dense as the client starts out
/// with, because the first tiles are made before the settings are read.
Json settings() {
    return {
        {"resolution_width", 960}, {"resolution_height", 540}, {"fullscreen", 0}, {"vsync", 0},
        {"sound_muted", 1}, {"check_for_updates", 0},
        {"antialiasing", 0}, {"fxaa", 0}, {"upscaling_mode", 0}, {"texture_filtering", 4},
        {"brightness", 50}, {"view_distance", 1200}, {"environment_detail", 100},
        {"ground_clutter_density", 100}, {"ground_clutter_distance", 140}, {"grass_enabled", 0},
        {"particle_density", 100}, {"shadows", 1}, {"shadow_distance", 300},
        {"ray_traced_lighting", 0}, {"normal_mapping", 1}, {"normal_map_strength", 0.8},
        {"pom", 1}, {"pom_quality", 1}, {"water_refraction", 1}, {"fog_sky_blend", 0.7},
        {"fog_strength", 0.4}, {"light_shafts", 0}, {"sun_shafts", 1}, {"lens_flare", 1},
        {"sharp_stars", 1}, {"idle_camera_orbit", 0}, {"show_latency_meter", 0},
    };
}

Json readJson(const fs::path& path) {
    std::ifstream file(path);
    if (!file) return Json::object();
    return Json::parse(file);
}

class Scene {
public:
    explicit Scene(const std::string& name)
        : name_(name), path_(fs::path(WOWEE_SCENE_DIR) / (name + ".json")),
          expectedPath_(fs::path(WOWEE_SCENE_DIR) / (name + ".expected.json")),
          out_(fs::path(WOWEE_RENDER_OUT) / name), json_(readJson(path_)) {
        for (const auto& view : json_.at("views")) views_.push_back(view.at("name"));
    }

    void check() {
        const fs::path client = WOWEE_CLIENT;
        if (!fs::is_regular_file(client)) SKIP("the client is not built: " << client);
        const auto driver = findSoftwareDriver();
        if (!driver) SKIP("Mesa's software Vulkan driver is not installed (package mesa-vulkan-drivers)");

        fs::remove_all(out_ / "data");
        if (json_.value("world", "") == "fake") {
            writeFakeWorld(out_ / "data");
        } else if (const auto data = findGameData(client)) {
            linkGameData(*data, out_ / "data");
        } else {
            SKIP("there is no extracted WotLK data; WOW_DATA_PATH names the folder");
        }

        run_ = {.client = client, .driver = *driver, .scene = path_, .data = out_ / "data",
                .shaderCache = out_.parent_path() / "shader-cache"};
        Json all = settings();
        if (json_.contains("settings")) all.update(json_.at("settings"));
        for (const auto& [key, value] : all.items()) run_.settings[key] = value.dump();

        Pictures pictures;
        const std::string why = draw("pictures", {}, pictures);
        INFO(why);
        REQUIRE(why.empty());

        // Each reports what it finds at once: the rest takes a while and may be
        // cut short.
        const bool asExpected = compareWithExpected(pictures);
        const bool sameWithout = compareWithoutOptimisations(pictures);
        INFO("pictures: " << (out_ / "pictures").string());
        const fs::path good = out_ / "last-good";
        if (fs::is_directory(good)) UNSCOPED_INFO("the last ones that passed: " << good.string());
        REQUIRE((asExpected && sameWithout));

        fs::remove_all(good);
        fs::create_directories(good);
        for (const std::string& view : views_) {
            fs::copy(out_ / "pictures" / (view + ".png"), good / (view + ".png"));
        }
    }

private:
    /// "" and the pictures, or why there are none.
    std::string draw(const std::string& folder, const std::vector<std::string>& switches,
                     Pictures& pictures) {
        run_.out = out_ / folder;
        run_.switches = switches;
        if (std::string why = runClient(run_); !why.empty()) return why;
        for (const std::string& view : views_) {
            pictures.emplace(view, run_.out / (view + ".png"));
        }
        return "";
    }

    bool compareWithExpected(const Pictures& pictures) {
        if (wowee::core::envFlagEnabled("WOWEE_RENDER_UPDATE")) {
            Json numbers = Json::object();
            for (const std::string& view : views_) {
                numbers[view] = pictures.at(view).cells().toText();
            }
            std::ofstream(expectedPath_) << numbers.dump(1) << '\n';
            WARN("wrote " << expectedPath_.string());
        }

        bool good = true;
        const Json expected = readJson(expectedPath_);
        for (const std::string& view : views_) {
            const auto rows = expected.value(view, std::vector<std::string>{});
            const auto wanted = Cells::fromText(rows);
            const std::string difference =
                wanted ? pictures.at(view).cells().differenceFrom(*wanted)
                       : "no numbers to compare with; look at the picture and run with "
                         "WOWEE_RENDER_UPDATE=1";
            if (difference.empty()) continue;
            FAIL_CHECK(name_ << " " << view << ": " << difference);
            good = false;
        }
        return good;
    }

    bool compareWithoutOptimisations(const Pictures& pictures) {
        const std::string together = changedBy(kSwitches, "optimisations-off", pictures);
        if (together.empty()) return true;
        // Which of them it is, one start of the client each.
        bool found = false;
        for (const std::string& name : kSwitches) {
            const std::string alone = changedBy({name}, name, pictures);
            if (alone.empty()) continue;
            FAIL_CHECK("with " << name << "=1:" << alone);
            found = true;
        }
        // Two that matter only together, or a picture that varies.
        if (!found) FAIL_CHECK("with every switch set, though with none of them alone:" << together);
        return false;
    }

    /// Which views the switches change, a line each.
    std::string changedBy(const std::vector<std::string>& switches, const std::string& folder,
                          const Pictures& pictures) {
        Pictures others;
        if (const std::string why = draw(folder, switches, others); !why.empty()) return "\n  " + why;
        std::string lines;
        for (const std::string& view : views_) {
            const size_t changed = pictures.at(view).changedPixels(others.at(view));
            if (changed <= kStrayPixels) continue;
            const fs::path mask = out_ / folder / (view + ".changed.png");
            pictures.at(view).writeChanges(others.at(view), mask);
            lines += "\n  " + view + " differs in " + std::to_string(changed) + " pixels, white in " +
                     mask.string();
        }
        return lines;
    }

    std::string name_;
    fs::path path_;
    fs::path expectedPath_;
    fs::path out_;
    Json json_;
    std::vector<std::string> views_;
    ClientRun run_;
};

} // namespace

// The fake world.
TEST_CASE("fake_land", "[render]") { Scene("fake_land").check(); }
TEST_CASE("fake_models", "[render]") { Scene("fake_models").check(); }
TEST_CASE("fake_named", "[render]") { Scene("fake_named").check(); }
TEST_CASE("fake_people", "[render]") { Scene("fake_people").check(); }
TEST_CASE("fake_creatures", "[render]") { Scene("fake_creatures").check(); }
TEST_CASE("fake_action", "[render]") { Scene("fake_action").check(); }
TEST_CASE("fake_player", "[render]") { Scene("fake_player").check(); }
TEST_CASE("fake_interface", "[render]") { Scene("fake_interface").check(); }
TEST_CASE("fake_sky", "[render]") { Scene("fake_sky").check(); }
TEST_CASE("fake_weather", "[render]") { Scene("fake_weather").check(); }
TEST_CASE("fake_house", "[render]") { Scene("fake_house").check(); }
TEST_CASE("fake_cellar", "[render]") { Scene("fake_cellar").check(); }
TEST_CASE("fake_plain", "[render]") { Scene("fake_plain").check(); }
TEST_CASE("fake_quality", "[render]") { Scene("fake_quality").check(); }
TEST_CASE("fake_fsr1", "[render]") { Scene("fake_fsr1").check(); }
TEST_CASE("fake_fsr3", "[render]") { Scene("fake_fsr3").check(); }
TEST_CASE("fake_traced", "[render]") { Scene("fake_traced").check(); }

// The game's own files, for what the fake ones cannot vouch for.
TEST_CASE("ragefire", "[render]") { Scene("ragefire").check(); }
TEST_CASE("eastern_kingdoms", "[render]") { Scene("eastern_kingdoms").check(); }
TEST_CASE("barrens", "[render]") { Scene("barrens").check(); }
TEST_CASE("outland", "[render]") { Scene("outland").check(); }
TEST_CASE("northrend", "[render]") { Scene("northrend").check(); }
